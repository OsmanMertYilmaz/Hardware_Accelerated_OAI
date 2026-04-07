/*
 * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The OpenAirInterface Software Alliance licenses this file to You under
 * the OAI Public License, Version 1.0  (the "License"); you may not use this file
 * except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.openairinterface.org/?page_id=698
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *-------------------------------------------------------------------------------
 * For more information about the OpenAirInterface (OAI) Software Alliance:
 *      contact@openairinterface.org
 */

/*! \file PHY/NR_TRANSPORT/nr_ulsch_decoding_slot.c
 * \brief Top-level routines for decoding  LDPC (ULSCH) transport channels from 38.212, V15.4.0 2018-12
 */

// [from gNB coding]
#include "PHY/defs_gNB.h"
#include "PHY/CODING/coding_extern.h"
#include "PHY/CODING/coding_defs.h"
#include "PHY/CODING/lte_interleaver_inline.h"
#include "PHY/CODING/nrLDPC_coding/nrLDPC_coding_interface.h"
#include "PHY/CODING/nrLDPC_extern.h"
#include "PHY/NR_TRANSPORT/nr_transport_common_proto.h"
#include "PHY/NR_TRANSPORT/nr_transport_proto.h"
#include "PHY/NR_TRANSPORT/nr_ulsch.h"
#include "PHY/NR_TRANSPORT/nr_dlsch.h"
#include "SCHED_NR/sched_nr.h"
#include "SCHED_NR/fapi_nr_l1.h"
#include "defs.h"
#include "common/utils/LOG/vcd_signal_dumper.h"
#include "common/utils/LOG/log.h"
#include <syscall.h>

#include "radio/USRP/rfnoc_coding.hpp"
// #define DEBUG_ULSCH_DECODING
// #define gNB_DEBUG_TRACE

#define OAI_UL_LDPC_MAX_NUM_LLR 27000 // 26112 // NR_LDPC_NCOL_BG1*NR_LDPC_ZMAX = 68*384
// #define DEBUG_CRC
#ifdef DEBUG_CRC
#define PRINT_CRC_CHECK(a) a
#else
#define PRINT_CRC_CHECK(a)
#endif

#define NULL_ADDR_START_STATIC 25568
#define NUM_OF_ULSCH_REG 8
// #define RFNOC_DECODING_DEBUG 
// #define OAI_DECODING  

// extern double cpuf;

pthread_t decoding_threadID;
decoding_t decoding_thread;
pthread_t rfnoc_recv_threadID;
rfnoc_recv_t rfnoc_recv_thread;

static const uint8_t index_k0[2][4] = {{0, 17, 33, 56}, {0, 13, 25, 43}};
static const double scale_snr[20] = {1.0833, 1.0000, 0.9167, 0.8333, 0.7500, 0.6667, 0.5833, 0.5000, 0.4792, 0.4583, 
                                     0.4375, 0.4167, 0.3958, 0.3750, 0.3542, 0.3333, 0.3125, 0.2917, 0.2708, 0.2500};


uint32_t get_k0_decoding(nrLDPC_TB_decoding_parameters_t* impp) {
  uint32_t N = (impp->BG == 1) ? (BG1_LEN * impp->Z) : (BG2_LEN * impp->Z);
  uint32_t Ncb;
  if (impp->tbslbrm == 0)
    Ncb = N;
  else {
    uint32_t Nref = 3 * impp->tbslbrm / (2 * impp->C); 
    Ncb = min(N, Nref);
  }

  return ((index_k0[impp->BG - 1][impp->rv_index] * Ncb / N) * impp->Z);
}

int nrULSCH_decoding_LLR(void* rx_data,
                         uint8_t* output, 
                         int32_t** decoding_in,
                         PHY_VARS_gNB* gNB,
                         nrLDPC_TB_decoding_parameters_t* impp,
                         int E,
                         int nof_segment,
                         int idx_segment,
                         uint32_t ldpc_de_user_reg,
                         bool* decode_success)
{
  int num_of_in_samples = (int)(ceil((float)E / impp->Qm));
  *decoding_in = (int32_t*)malloc(num_of_in_samples * sizeof(int32_t));
  int num_of_out_samples = (ldpc_de_user_reg & 0x1FF) + 1;
  uint8_t* decoding_out = (uint8_t*)malloc(num_of_out_samples * RFNOC_PKG_BIT_LEN * sizeof(uint8_t));

  if (decoding_in == NULL || decoding_out == NULL) {
    fprintf(stderr, "Memory allocation failed!\n");
    free(decoding_in);  
    free(decoding_out);
    exit(EXIT_FAILURE);
  }

  int32_t *rx_datas = (int32_t *)rx_data; 

  memcpy(*decoding_in, rx_datas, num_of_in_samples * sizeof(uint32_t));
  memset(decoding_out, 0, num_of_out_samples * RFNOC_PKG_BIT_LEN * sizeof(uint8_t));
  
  *decode_success = rfnoc_nr_decoder_LLR(gNB->r, *decoding_in, decoding_out, num_of_in_samples, num_of_out_samples);
  // if (*decode_success) { printf("Decode Success\n"); } else { printf("Decode Not Success\n"); }  
  memcpy(output, decoding_out, num_of_out_samples * RFNOC_PKG_BIT_LEN* sizeof(uint8_t));

  free(decoding_out);

  return (int)(!(*decode_success));
}

bool nrULSCH_decoding_send(void* rx_data,
                           uint32_t* user_regs,
                           int32_t** decoding_in,
                           PHY_VARS_gNB* gNB,
                           nrLDPC_TB_decoding_parameters_t* impp,
                           int E,
                           int C)
{
  int num_of_samples = (int)(ceil((float)E / impp->Qm));
  int num_of_in_samples = num_of_samples + NUM_OF_ULSCH_REG;
  *decoding_in = (int32_t*)malloc(num_of_samples * sizeof(int32_t));

  int32_t *rx_datas = (int32_t *)rx_data; 
  memcpy(*decoding_in, rx_datas, num_of_samples * sizeof(int32_t));

  // if (C) {
  //   for(int i = 0; i < num_of_samples; i++)
  //     printf("DIN %08X ", rx_datas[i]);
  // } 

  int num_of_send_samples = rfnoc_nr_decoder_send(gNB->r, user_regs, *decoding_in, NUM_OF_ULSCH_REG, num_of_samples);

  return (num_of_in_samples == num_of_send_samples);
}

void nrULSCH_decoding_recv(uint8_t* output, 
                           PHY_VARS_gNB* gNB,
                           nrLDPC_TB_decoding_parameters_t* impp,
                           uint32_t ldpc_de_user_reg,
                           int E,
                           bool* decode_success)
{
  int num_of_out_samples = (ldpc_de_user_reg & 0x1FF); 
  uint8_t* decoding_out = (uint8_t*)malloc((num_of_out_samples + 1) * RFNOC_PKG_BIT_LEN * sizeof(uint8_t)); // +1 for Register

  memset(decoding_out, 0, (num_of_out_samples + 1) * RFNOC_PKG_BIT_LEN * sizeof(uint8_t));
  
  rfnoc_nr_decoder_recv(gNB->r, decoding_out, (num_of_out_samples + 1), decode_success);

  // for(int i = 0; i < num_of_out_samples; i++)
  //   printf("DOUT: %d\n", decoding_out[i]);

  memcpy(output, decoding_out, num_of_out_samples * RFNOC_PKG_BIT_LEN * sizeof(uint8_t));
  // *decode_success = ((decoding_out[num_of_out_samples] >> 7) & (1U)); 
  if (*decode_success) { printf("Decode Success\n"); } else { printf("Decode Not Success\n"); }  
  free(decoding_out);
}

uint32_t generate_llr_est_user_reg(llr_est_ctrl_params* ctrl, 
                                   nrLDPC_TB_decoding_parameters_t* impp,
                                   float snr_est,
                                   int E) 
{
  ctrl->snr_est = snr_est ; 
  ctrl->snr_est = ctrl->snr_est * 2 ;
  int8_t snr_est_db = dB_fixed((uint32_t)snr_est);
  snr_est_db = min(snr_est_db-1, 19);
  snr_est_db = max(snr_est_db, 0);
  ctrl->snr_est = ctrl->snr_est * scale_snr[snr_est_db]; 
  // ctrl->snr_est = ctrl->snr_est / 2 ; 
  ctrl->snr_est = (ctrl->snr_est < 511) ? (int)(ctrl->snr_est * (1 << 6)) : (int)(511 << 6);
  //ctrl->snr_est = 10 ; 
  ctrl->reserved_msb = 0;
  ctrl->num_of_blocks = (int)(ceil((float)(E / impp->Qm) / RFNOC_MAX_NUM_PKG));
  ctrl->mod_order = impp->Qm;
  ctrl->reserved_lsb = 0;

  printf("Init SNR: %f | SNR: %d dB | %d linear, Qm: %d, # Symbols: %d, # Blocks: %d\n", snr_est,
                                                                                         dB_fixed((uint32_t)(ctrl->snr_est)), 
                                                                                         (ctrl->snr_est), 
                                                                                         impp->Qm, 
                                                                                         (int)((float)E / impp->Qm), 
                                                                                         ctrl->num_of_blocks);

  uint32_t user_reg = ( (ctrl->snr_est << 16)
                      | (ctrl->reserved_msb << 9)
                      | (ctrl->num_of_blocks << 5)
                      | (ctrl->mod_order << 1)
                      | (ctrl->reserved_lsb << 0) );

  // printf("LLR_EST_USER_REG  %08X\n", user_reg);
  return user_reg;
}


uint32_t generate_descramble_user_reg(descramble_ctrl_params* ctrl,
                                      nfapi_nr_pusch_pdu_t* rel15,
                                      int16_t num_of_segments,
                                      int E,
                                      uint8_t reg_idx) 
{
  uint32_t user_reg = 0;
  int num_of_pkg = 0;
  switch (reg_idx) 
  {
    case 0:
      printf("n_RNTI: %d, q: %d, Nid: %d, # Segment: %d\n", rel15->rnti, 
                                                            0,  
                                                            rel15->data_scrambling_id,
                                                            num_of_segments);
    
      ctrl->reg0.n_RNTI = rel15->rnti;
      ctrl->reg0.q = 0;
      ctrl->reg0.Nid = rel15->data_scrambling_id;
      ctrl->reg0.num_of_segments = num_of_segments;

      user_reg = ( (ctrl->reg0.n_RNTI        << 16)
                 | (ctrl->reg0.q             << 15)
                 | (ctrl->reg0.Nid           << 5)
                 | (ctrl->reg0.num_of_segments << 0) );

      // printf("DESCRAMBLE_USER_REG0  %08X\n", user_reg);
      return user_reg;
    case 1:
      num_of_pkg = (int)(ceil((ceil((float)E / 4)) / RFNOC_MAX_NUM_PKG));
      num_of_pkg = 1 ;
      printf("E: %d, # Packet: %d\n", E, num_of_pkg);
      
      ctrl->reg1.reserved_lsb = 0;
      ctrl->reg1.reserved_msb = 1;
      ctrl->reg1.num_of_pkg = num_of_pkg;
      ctrl->reg1.E = E;

      user_reg = ( (ctrl->reg1.E             << 16)
                 | (ctrl->reg1.num_of_pkg    << 5)
                 | (ctrl->reg1.reserved_msb  << 3)
                 | (ctrl->reg1.reserved_lsb  << 0) );

      // printf("DESCRAMBLE_USER_REG1  %08X\n", user_reg);
      return user_reg;
    default:
      return user_reg;
  } 

}

uint32_t generate_deintlr_user_reg(deintlr_ctrl_params* ctrl, 
                                   int E,
                                   uint8_t Qm) 
{
  ctrl->reserved_msb = 0;
  ctrl->mem_block_len = E / Qm; 
  ctrl->reserved_lsb = 0;
  ctrl->num_of_blocks = (int)(ceil((float)(ctrl->mem_block_len) / (RFNOC_MAX_NUM_PKG)));
  ctrl->mod_order = Qm;

  printf("E: %d, Qm: %d, Block Len: %d, # Blocks: %d\n", E, Qm, ctrl->mem_block_len, ctrl->num_of_blocks);

  uint32_t user_reg = ( (ctrl->reserved_msb << 30)
                      | (ctrl->mem_block_len << 16)
                      | (ctrl->reserved_lsb << 8)
                      | (ctrl->num_of_blocks << 4)
                      | (ctrl->mod_order << 0) );

  // printf("DEINTLR_USER_REG  %08X\n", user_reg);
  return user_reg;
}

uint32_t generate_depunc_user_reg(rfnoc_state_t* rfnoc,
                                  depunc_ctrl_params* ctrl,
                                  nrLDPC_TB_decoding_parameters_t* impp,
                                  NR_gNB_ULSCH_t* ulsch,
                                  uint8_t ULSCH_id,
                                  int E,
                                  int* mem_select,
                                  uint16_t* mem_position,
                                  uint16_t* tmp_position,
                                  int* empty_mem,
                                  int segment_idx,
                                  int decode_success,
                                  uint32_t* user_reg) 
{  
  int Kp = impp->K - impp->F;
  uint32_t temp = (int)(ceil(((2.0f * impp->Z / (float)16)))) * 16;
  uint32_t Ncb = 0;
  uint32_t null_addr_start =  Kp - (2*impp->Z) + temp;
  uint32_t k0 = get_k0_decoding(impp);
  uint8_t k0_gt0_flag = k0 >0; 
  int null_addr_inc = impp->F;
  int mem_clear_flag = 1;
  bool wflag = true;

  if(null_addr_inc == 0) {
    null_addr_start = NULL_ADDR_START_STATIC; 
  }

  for (int r = 0; r < NUM_OF_PUNC_REG; r++) {
    switch (r)
    {
      case 0:
        Ncb = (int)ceil((float)((impp->BG == 1) ? BG1_LEN : BG2_LEN) * impp->Z);
        ctrl->reg0.reg_msb = 0;
        ctrl->reg0.reg_lsb = 0;
        ctrl->reg0.mem_write_start = k0 + temp;

        int buff_size = Ncb + temp;
        int buff_size_reg = (int)(ceil((float)buff_size / 16));
        int buff_size_rem = buff_size % 16;

        printf("ACK Status: %s\n", ulsch->ack_status ? "ACK" : "NAK");
        if (!ulsch->ack_status && (k0 > 0)) {
          mem_clear_flag = 0;
        }
      
        ctrl->reg0.buff_size_reg = buff_size_reg;
        ctrl->reg0.buff_size_rem = buff_size_rem;
        
        printf("Ncb: %d, Zc: %d, temp:%d, Buff Size: %d, Buff_Rem Size: %d, mem_write_start: %d, null_addr_start: %d\n", 
                Ncb,
                impp->Z,
                temp,
                ctrl->reg0.buff_size_reg,
                ctrl->reg0.buff_size_rem,
                ctrl->reg0.mem_write_start,
                null_addr_start);

        user_reg[r] = ( (ctrl->reg0.reg_msb << 31)
                      | (ctrl->reg0.buff_size_reg << 20)
                      | (ctrl->reg0.buff_size_rem << 16)
                      | (ctrl->reg0.reg_lsb << 15)
                      | (ctrl->reg0.mem_write_start << 0) );
        
        // printf("DEPUNC_USER_REG%d  %08X\n", r, user_reg[r]);
        break;

      case 1:
        ctrl->reg1.reg_msb = 0;
        ctrl->reg1.null_addr_start = null_addr_start;
        ctrl->reg1.reg_lsb = 1;
        ctrl->reg1.null_addr_inc = null_addr_inc;
        
        printf("K: %d, K': %d, F: %d\n", impp->K, Kp, ctrl->reg1.null_addr_inc);

        user_reg[r] = ( (ctrl->reg1.reg_msb << 31)
                      | (ctrl->reg1.null_addr_start << 16)
                      | (ctrl->reg1.reg_lsb << 15)
                      | (ctrl->reg1.null_addr_inc << 0) );

        // printf("DEPUNC_USER_REG%d  %08X\n", r, user_reg[r]);
        break;

      case 2:
        printf("!ulsch->ack_status && (k0 > 0): %d\n", !ulsch->ack_status && (k0 > 0));
        if (!ulsch->ack_status && (k0 > 0)) {
          for (int i = 0; i < NUM_OF_MEMORY; i++) {
            if ((mem_position[i] & 0xFF) == ULSCH_id) {
              if (((mem_position[i] >> 8) & 0xFF) == segment_idx) {
                *mem_select = i;
                wflag = false;
              } 
            } 

          } 
        } else {
          for (int i = 0; i < NUM_OF_MEMORY; i++) {
            if (mem_position[i] == ULSCH_id) {
              mem_position[i] = 0xFFFF;
              tmp_position[i] = 0xFFFF;
              *empty_mem += 1;
            } 
          } 
        } 

        ctrl->reg2.reg_msb = 1;
        ctrl->reg2.reserved = 0;
        ctrl->reg2.k0_gt0_flag = k0_gt0_flag ; 
        ctrl->reg2.mem_clear =  mem_clear_flag; 
        ctrl->reg2.null_addr_end = 16 - ((ctrl->reg1.null_addr_start + ctrl->reg1.null_addr_inc) % 16);
        ctrl->reg2.reg_lsb = 0;
        ctrl->reg2.mem_select = *mem_select;
        ctrl->reg2.harq_retransmit = (!ulsch->ack_status) ? 1 : 0;
        ctrl->reg2.lifting_factor = impp->Z;
          
        printf("mem_select %d, null_addr_end: %d, lifting_factor: %d\n", ctrl->reg2.mem_select, ctrl->reg2.null_addr_end, ctrl->reg2.lifting_factor);

        if (*empty_mem > impp->C && wflag) {
          if (decode_success || impp->C > 1) {
            tmp_position[*mem_select] = (segment_idx << 8) | ULSCH_id; 
            while (tmp_position[*mem_select] != 0xFFFF)
              *mem_select = (*mem_select + 1) % NUM_OF_MEMORY;
          } 
        }  

        user_reg[r] = ( (ctrl->reg2.reg_msb << 31)
                      | (ctrl->reg2.reserved << 23)
                      | (ctrl->reg2.k0_gt0_flag << 22)            
                      | (ctrl->reg2.mem_clear << 21)        
                      | (ctrl->reg2.null_addr_end << 16)
                      | (ctrl->reg2.reg_lsb << 15)
                      | (ctrl->reg2.mem_select << 11)
                      | (ctrl->reg2.harq_retransmit << 10)
                      | (ctrl->reg2.lifting_factor << 0) );

        // printf("DEPUNC_USER_REG%d  %08X\n", r, user_reg[r]);
        break;

      default:
        return 0;
    } 
  }
  return 0;
}

void z_to_zset_decoding(ldpc_de_ctrl_params* ctrl, int Z) {
  int a_set[] ={2, 3, 5, 7, 9, 11, 13, 15};
  int res = Z;
  while (res > 1) {
      if (is_in_array(res, a_set, sizeof(a_set)/sizeof(int))) {
          break;
      }
      res /= 2;
  } 
  if (res > 1) {
    switch (res)
    {
      case 2:
        ctrl->z_set = 0;
        break;
      case 3:
        ctrl->z_set = 1;
        break;
      case 5:
        ctrl->z_set = 2;
        break;
      case 7:
        ctrl->z_set = 3;
        break;
      case 9:
        ctrl->z_set = 4;
        break;
      case 11:
        ctrl->z_set = 5;
        break;
      case 13:
        ctrl->z_set = 6;
        break;
      case 15:
        ctrl->z_set = 7;
        break;
      default:
        break;
  }
    ctrl->z_j = log2(Z / res);
  } else
    printf("z_set and z_j cannot not found.\n");  
}

uint32_t generate_ldpc_de_user_reg(ldpc_de_ctrl_params* ctrl,
                                   nrLDPC_TB_decoding_parameters_t* impp,
                                   float snr_est) 
{
  ctrl->reserved = 0;
  ctrl->mb = impp->BG == 1 ? 2+((BG1_LEN*impp->Z - impp->K) / impp->Z) :
                             2+((BG2_LEN*impp->Z - impp->K) / impp->Z);
  if (impp->BG == 1)
    ctrl->bg = 0;
  else
    ctrl->bg = 1;

  z_to_zset_decoding(ctrl, impp->Z); 

  ctrl->pkg_size = (int)ceil((double)impp->K /  RFNOC_PKG_BIT_LEN);
   if(snr_est > 10)
     ctrl->LLR_scale = 0;  
   else if (snr_est > 2.5)
     ctrl->LLR_scale = 0;  
   else 
     ctrl->LLR_scale = 0;  
  //ctrl->LLR_scale = 0;  
  uint32_t user_reg = (ctrl->mb << 26) |
                      (ctrl->bg << 23) |
                      (ctrl->z_set << 20) |
                      (ctrl->z_j << 17) |
                      (ctrl->reserved << 11) |
                      (ctrl->LLR_scale << 9) |
                      (ctrl->pkg_size);
  
  printf("mb: %d, bg: %d, z_set: %d, z_j: %d, pkg_size: %d\n", ctrl->mb, 
                                                               ctrl->bg, 
                                                               ctrl->z_set, 
                                                               ctrl->z_j, 
                                                               ctrl->pkg_size);                  
  
   printf("LDPC_DE_USER_REG  %08X\n", user_reg);
  return user_reg;
}

void set_decoder_user_reg(rfnoc_state_t* r,
                          uint32_t llr_est_user_reg,
                          uint32_t deintlr_user_reg,
                          uint32_t* depunc_user_reg,
                          uint32_t ldpc_de_user_reg,
                          uint32_t* descramble_user_reg) 
{
  set_nr_decoder_user_reg(r, llr_est_user_reg, 0);
  for (int i = 0; i < NUM_OF_SCRAMBLE_REG; ++i)
    set_nr_decoder_user_reg(r, descramble_user_reg[i], i*4 + 24);
  set_nr_decoder_user_reg(r, deintlr_user_reg, 4);
  for (int i = 0; i < NUM_OF_PUNC_REG; ++i)
    set_nr_decoder_user_reg(r, depunc_user_reg[i], i*4 + 8);
  set_nr_decoder_user_reg(r, ldpc_de_user_reg, 20);
} 

void* rfnoc_decode_worker(void *arg) {
  decoding_t *job = (decoding_t *)arg;

  PHY_VARS_gNB* phy_vars_gNB =  job->decoding_data->phy_vars_gNB;
  nrLDPC_TB_decoding_parameters_t* TB_parameters = job->decoding_data->TB_parameters;
  uint8_t ULSCH_id = job->decoding_data->ULSCH_id;
  NR_gNB_ULSCH_t *ulsch = &phy_vars_gNB->ulsch[ULSCH_id];
  NR_UL_gNB_HARQ_t *harq_process = ulsch->harq_process;
  nfapi_nr_pusch_pdu_t *rel15 = &harq_process->ulsch_pdu;
  void *ulsch_llr = phy_vars_gNB->pusch_vars[ULSCH_id].llr;

  float snr_est = job->decoding_data->snr_est;

  uint32_t r_offset = job->segment_data->r_offset;
  int ret_decoder = 0;

  for (int r = 0; r < TB_parameters->C; r++) {
    uint32_t user_regs[NUM_OF_ULSCH_REG]; 
    uint8_t reg_id = 0; 
    nrLDPC_segment_decoding_parameters_t *segment_parameters = &TB_parameters->segments[r];
    segment_parameters->E = nr_get_E(TB_parameters->G, TB_parameters->C, TB_parameters->Qm, TB_parameters->nb_layers, r);
    segment_parameters->R = nr_get_R_ldpc_decoder(TB_parameters->rv_index,
                                                  segment_parameters->E,
                                                  TB_parameters->BG,
                                                  TB_parameters->Z,
                                                  &harq_process->llrLen,
                                                  harq_process->round);
    segment_parameters->llr = ulsch_llr + r_offset;
    segment_parameters->d = harq_process->d[r];
    segment_parameters->d_to_be_cleared = &harq_process->d_to_be_cleared[r];
    segment_parameters->c = harq_process->c[r];

    int32_t* decoding_in = job->decoding_data->decoding_in[r];

    user_regs[reg_id++] = generate_llr_est_user_reg(job->decoding_data->llr_est_ctrl, TB_parameters, snr_est, segment_parameters->E);
    for (int i = 0; i < NUM_OF_SCRAMBLE_REG; ++i) {
      user_regs[reg_id++] = generate_descramble_user_reg(job->decoding_data->descramble_ctrl, rel15, TB_parameters->C, segment_parameters->E, i);
    } 
    user_regs[reg_id++] = generate_deintlr_user_reg(job->decoding_data->deintlr_ctrl, segment_parameters->E, TB_parameters->Qm);
    generate_depunc_user_reg(phy_vars_gNB->r,
                            job->decoding_data->depunc_ctrl,
                            TB_parameters,
                            ulsch,
                            ULSCH_id,
                            segment_parameters->E,
                            &(job->segment_data->mem_select),
                            job->segment_data->mem_position,
                            job->segment_data->tmp_position,
                            job->segment_data->empty_mem,
                            r,
                            ret_decoder,
                            &(user_regs[reg_id]));
    user_regs[reg_id + NUM_OF_PUNC_REG] = generate_ldpc_de_user_reg(job->decoding_data->ldpc_ctrl, TB_parameters, snr_est);
    ret_decoder = nrULSCH_decoding_send(segment_parameters->llr, 
                                        user_regs,
                                        &decoding_in,
                                        phy_vars_gNB,
                                        TB_parameters,
                                        segment_parameters->E,
                                        TB_parameters->C);
  } 
 
  return NULL;
} 

void* rfnoc_recv_worker(void *arg) {
  rfnoc_recv_t *job = (rfnoc_recv_t *)arg;

  PHY_VARS_gNB* phy_vars_gNB =  job->recv_segment_data->phy_vars_gNB;
  nrLDPC_TB_decoding_parameters_t* TB_parameters = job->recv_segment_data->TB_parameters;
  uint8_t** rfnoc_decoding_out = job->recv_segment_data->decoding_out;
  float snr_est = job->recv_segment_data->snr_est;

  ldpc_de_ctrl_params *ldpc_ctrl = malloc(sizeof(ldpc_de_ctrl_params));
  if (ldpc_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }
  uint32_t ldpc_de_user_reg = generate_ldpc_de_user_reg(ldpc_ctrl, TB_parameters, snr_est);

  for (int r = 0; r < TB_parameters->C; r++) {
    nrLDPC_segment_decoding_parameters_t *segment_parameters = &TB_parameters->segments[r];
    segment_parameters->decodeSuccess = false;
    nrULSCH_decoding_recv(rfnoc_decoding_out[r],
                          phy_vars_gNB,
                          TB_parameters,
                          ldpc_de_user_reg,
                          segment_parameters->E,
                          &(segment_parameters->decodeSuccess)); 
  }
  free(ldpc_ctrl);
  return NULL;
}



void free_gNB_ulsch(NR_gNB_ULSCH_t *ulsch, uint16_t N_RB_UL)
{
  uint16_t a_segments = MAX_NUM_NR_ULSCH_SEGMENTS_PER_LAYER * NR_MAX_NB_LAYERS; // number of segments to be allocated

  if (N_RB_UL != 273) {
    a_segments = a_segments * N_RB_UL;
    a_segments = a_segments / 273 + 1;
  }

  if (ulsch->harq_process) {
    if (ulsch->harq_process->b) {
      free_and_zero(ulsch->harq_process->b);
      ulsch->harq_process->b = NULL;
    }
    for (int r = 0; r < a_segments; r++) {
      free_and_zero(ulsch->harq_process->c[r]);
      free_and_zero(ulsch->harq_process->d[r]);
    }
    free_and_zero(ulsch->harq_process->c);
    free_and_zero(ulsch->harq_process->d);
    free_and_zero(ulsch->harq_process->d_to_be_cleared);
    free_and_zero(ulsch->harq_process);
    ulsch->harq_process = NULL;
  }
}

NR_gNB_ULSCH_t new_gNB_ulsch(uint8_t max_ldpc_iterations, uint16_t N_RB_UL)
{
  uint16_t a_segments = MAX_NUM_NR_ULSCH_SEGMENTS_PER_LAYER * NR_MAX_NB_LAYERS; // number of segments to be allocated

  if (N_RB_UL != 273) {
    a_segments = a_segments * N_RB_UL;
    a_segments = a_segments / 273 + 1;
  }

  uint32_t ulsch_bytes = a_segments * 1056; // allocated bytes per segment
  NR_gNB_ULSCH_t ulsch = {0};

  ulsch.max_ldpc_iterations = max_ldpc_iterations;
  ulsch.harq_pid = -1;
  ulsch.active = false;

  NR_UL_gNB_HARQ_t *harq = malloc16_clear(sizeof(*harq));
  init_abort(&harq->abort_decode);
  ulsch.harq_process = harq;
  harq->b = malloc16_clear(ulsch_bytes * sizeof(*harq->b));
  harq->c = malloc16_clear(a_segments * sizeof(*harq->c));
  harq->d = malloc16_clear(a_segments * sizeof(*harq->d));
  for (int r = 0; r < a_segments; r++) {
    harq->c[r] = malloc16_clear(8448 * sizeof(*harq->c[r]));
    harq->d[r] = malloc16_clear(68 * 384 * sizeof(*harq->d[r]));
  }
  harq->d_to_be_cleared = calloc(a_segments, sizeof(bool));
  AssertFatal(harq->d_to_be_cleared != NULL, "out of memory\n");
  return (ulsch);
}

int nr_ulsch_decoding(PHY_VARS_gNB *phy_vars_gNB,
                      NR_DL_FRAME_PARMS *frame_parms,
                      uint32_t frame,
                      uint8_t nr_tti_rx,
                      uint32_t *G,
                      uint8_t *ULSCH_ids,
                      int nb_pusch,
                      int mem_select,
                      uint16_t* mem_position,
                      int* empty_mem)
{
  VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_PHY_gNB_ULSCH_DECODING, 1);

#ifndef OAI_DECODING 
  llr_est_ctrl_params *llr_est_ctrl = malloc(sizeof(llr_est_ctrl_params));
  if (llr_est_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }

  descramble_ctrl_params *descramble_ctrl = malloc(sizeof(descramble_ctrl_params));
  if (descramble_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }

  ldpc_de_ctrl_params *ldpc_ctrl = malloc(sizeof(ldpc_de_ctrl_params));
  if (ldpc_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }

   depunc_ctrl_params *depunc_ctrl = malloc(sizeof(depunc_ctrl_params));
   if (depunc_ctrl == NULL) {
     perror("malloc");
     exit(EXIT_FAILURE);
   }

  deintlr_ctrl_params *deintlr_ctrl = malloc(sizeof(deintlr_ctrl_params));
  if (deintlr_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }
#endif  

  nrLDPC_TB_decoding_parameters_t TBs[nb_pusch];
  memset(TBs, 0, sizeof(TBs));
  // nrLDPC_slot_decoding_parameters_t slot_parameters = {.frame = frame,
  //                                                      .slot = nr_tti_rx,
  //                                                      .nb_TBs = nb_pusch,
  //                                                      .threadPool = &phy_vars_gNB->threadPool,
  //                                                      .TBs = TBs};

  int max_num_segments = 0;

  for (uint8_t pusch_id = 0; pusch_id < nb_pusch; pusch_id++) {
    uint8_t ULSCH_id = ULSCH_ids[pusch_id];
    NR_gNB_ULSCH_t *ulsch = &phy_vars_gNB->ulsch[ULSCH_id];
    NR_gNB_PUSCH *pusch = &phy_vars_gNB->pusch_vars[ULSCH_id];
    NR_UL_gNB_HARQ_t *harq_process = ulsch->harq_process;
    nfapi_nr_pusch_pdu_t *pusch_pdu = &harq_process->ulsch_pdu;

    nrLDPC_TB_decoding_parameters_t *TB_parameters = &TBs[pusch_id];

    TB_parameters->G = G[pusch_id];

    if (!harq_process) {
      LOG_E(PHY, "ulsch_decoding.c: NULL harq_process pointer\n");
      return -1;
    }

    // The harq_pid is not unique among the active HARQ processes in the instance so we use ULSCH_id instead
    TB_parameters->harq_unique_pid = ULSCH_id;

    // ------------------------------------------------------------------
    TB_parameters->nb_rb = pusch_pdu->rb_size;
    TB_parameters->Qm = pusch_pdu->qam_mod_order;
    TB_parameters->mcs = pusch_pdu->mcs_index;
    TB_parameters->nb_layers = pusch_pdu->nrOfLayers;
    // ------------------------------------------------------------------

    TB_parameters->processedSegments = &harq_process->processedSegments;
    harq_process->TBS = pusch_pdu->pusch_data.tb_size;

    TB_parameters->BG = pusch_pdu->maintenance_parms_v3.ldpcBaseGraph;
    TB_parameters->A = (harq_process->TBS) << 3;
    NR_gNB_PHY_STATS_t *stats = get_phy_stats(phy_vars_gNB, ulsch->rnti);
    if (stats) {
      stats->frame = frame;
      stats->ulsch_stats.round_trials[harq_process->round]++;
      for (int aarx = 0; aarx < frame_parms->nb_antennas_rx; aarx++) {
        stats->ulsch_stats.power[aarx] = dB_fixed_x10(pusch->ulsch_power[aarx]);
        stats->ulsch_stats.noise_power[aarx] = dB_fixed_x10(pusch->ulsch_noise_power[aarx]);
      }
      if (!harq_process->harq_to_be_cleared) {
        stats->ulsch_stats.current_Qm = TB_parameters->Qm;
        stats->ulsch_stats.current_RI = TB_parameters->nb_layers;
        stats->ulsch_stats.total_bytes_tx += harq_process->TBS;
      }
    }

    uint8_t harq_pid = ulsch->harq_pid;
    LOG_D(PHY,
          "ULSCH Decoding, harq_pid %d rnti %x TBS %d G %d mcs %d Nl %d nb_rb %d, Qm %d, Coderate %f RV %d round %d new RX %d\n",
          harq_pid,
          ulsch->rnti,
          TB_parameters->A,
          TB_parameters->G,
          TB_parameters->mcs,
          TB_parameters->nb_layers,
          TB_parameters->nb_rb,
          TB_parameters->Qm,
          pusch_pdu->target_code_rate / 10240.0f,
          pusch_pdu->pusch_data.rv_index,
          harq_process->round,
          harq_process->harq_to_be_cleared);

    // [hna] Perform nr_segmenation with input and output set to NULL to calculate only (C, K, Z, F)
    nr_segmentation(NULL,
                    NULL,
                    lenWithCrc(1, TB_parameters->A), // size in case of 1 segment
                    &TB_parameters->C,
                    &TB_parameters->K,
                    &TB_parameters->Z, // [hna] Z is Zc
                    &TB_parameters->F,
                    TB_parameters->BG);
    harq_process->C = TB_parameters->C;
    harq_process->K = TB_parameters->K;
    harq_process->Z = TB_parameters->Z;
    harq_process->F = TB_parameters->F;

    uint16_t a_segments = MAX_NUM_NR_ULSCH_SEGMENTS_PER_LAYER * TB_parameters->nb_layers; // number of segments to be allocated
    if (TB_parameters->C > a_segments) {
      LOG_E(PHY, "nr_segmentation.c: too many segments %d, A %d\n", harq_process->C, TB_parameters->A);
      return (-1);
    }
    if (TB_parameters->nb_rb != 273) {
      a_segments = a_segments * TB_parameters->nb_rb;
      a_segments = a_segments / 273 + 1;
    }
    if (TB_parameters->C > a_segments) {
      LOG_E(PHY, "Illegal harq_process->C %d > %d\n", harq_process->C, a_segments);
      return -1;
    }
    max_num_segments = max(max_num_segments, TB_parameters->C);

#ifdef DEBUG_ULSCH_DECODING
    printf("ulsch decoding nr segmentation Z %d\n", TB_parameters->Z);
    if (!frame % 100)
      printf("K %d C %d Z %d \n", TB_parameters->K, TB_parameters->C, TB_parameters->Z);
    printf("Segmentation: C %d, K %d\n", TB_parameters->C, TB_parameters->K);
#endif

    TB_parameters->max_ldpc_iterations = ulsch->max_ldpc_iterations;
    TB_parameters->rv_index = pusch_pdu->pusch_data.rv_index;
    TB_parameters->tbslbrm = pusch_pdu->maintenance_parms_v3.tbSizeLbrmBytes;
    TB_parameters->abort_decode = &harq_process->abort_decode;
    set_abort(&harq_process->abort_decode, false);
  }

  nrLDPC_segment_decoding_parameters_t segments[nb_pusch][max_num_segments];
  memset(segments, 0, sizeof(segments));

  uint8_t*** rfnoc_decoding_out = malloc(nb_pusch * sizeof(uint8_t**));
  if (rfnoc_decoding_out == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  } else {
    for (int pusch_id = 0; pusch_id < nb_pusch; pusch_id++) {
      uint8_t ULSCH_id = ULSCH_ids[pusch_id];
      NR_gNB_ULSCH_t *ulsch = &phy_vars_gNB->ulsch[ULSCH_id];
      NR_UL_gNB_HARQ_t *harq_process = ulsch->harq_process;
      rfnoc_decoding_out[pusch_id] = malloc(TBs[pusch_id].C * sizeof(uint8_t*));
      if (rfnoc_decoding_out[pusch_id] == NULL) {
        perror("malloc");
        exit(EXIT_FAILURE);
      } else {
        for (int r = 0; r < TBs[pusch_id].C; r++) {
          rfnoc_decoding_out[pusch_id][r] = 
            malloc((2* harq_process->K) * sizeof(uint8_t)); // 2 for memory overflow
          if (rfnoc_decoding_out[pusch_id][r] == NULL) {
            perror("malloc");
            exit(EXIT_FAILURE);
          } 
        } 
      } 
    } 
  } 

#ifndef RFNOC_LLR   
  uint32_t*** decoding_in = (uint32_t***)malloc(nb_pusch * sizeof(uint32_t**));
  for (uint8_t pusch_id = 0; pusch_id < nb_pusch; pusch_id++) { 
    decoding_in[pusch_id] = (uint32_t**)malloc(TBs[pusch_id].C * sizeof(uint32_t*));
  } 
#else 
  int32_t*** decoding_in = (int32_t***)malloc(nb_pusch * sizeof(int32_t**));
  for (uint8_t pusch_id = 0; pusch_id < nb_pusch; pusch_id++) { 
    decoding_in[pusch_id] = (int32_t**)malloc(TBs[pusch_id].C * sizeof(int32_t*));
  } 
#endif 
  uint16_t* tmp_position = malloc(sizeof(uint16_t) * NUM_OF_MEMORY);;
  memcpy(tmp_position, mem_position, sizeof(uint16_t) * NUM_OF_MEMORY);
  int ret_decoder = 0;
  for (uint8_t pusch_id = 0; pusch_id < nb_pusch; pusch_id++) {
    uint8_t ULSCH_id = ULSCH_ids[pusch_id];
    NR_gNB_ULSCH_t *ulsch = &phy_vars_gNB->ulsch[ULSCH_id];
    NR_UL_gNB_HARQ_t *harq_process = ulsch->harq_process;
    // nfapi_nr_pusch_pdu_t *rel15 = &harq_process->ulsch_pdu;
    void *ulsch_llr = phy_vars_gNB->pusch_vars[ULSCH_id].llr;
    NR_gNB_PUSCH *pusch_vars = &phy_vars_gNB->pusch_vars[ULSCH_id];

    float snr_est = (float)pusch_vars->ulsch_power_tot / (float)fmax(pusch_vars->ulsch_noise_power_tot, 1.0);

    if (!ulsch_llr) {
      LOG_E(PHY, "ulsch_decoding.c: NULL ulsch_llr pointer\n");
      return -1;
    }

    nrLDPC_TB_decoding_parameters_t *TB_parameters = &TBs[pusch_id];
    TB_parameters->segments = segments[pusch_id];
    *TB_parameters->processedSegments = 0;

    uint32_t r_offset = 0;
    printf("\nULSCH_id: %d\n", ULSCH_id);

    decoding_thread.decoding_data = (decoding_job_t*)malloc(sizeof(decoding_job_t));
    decoding_thread.decoding_data->phy_vars_gNB = phy_vars_gNB;
    decoding_thread.decoding_data->TB_parameters = TB_parameters;
    decoding_thread.decoding_data->pusch_id = pusch_id; 
    decoding_thread.decoding_data->ULSCH_id = ULSCH_id;
    decoding_thread.decoding_data->llr_est_ctrl = llr_est_ctrl;
    decoding_thread.decoding_data->descramble_ctrl = descramble_ctrl;
    decoding_thread.decoding_data->ldpc_ctrl = ldpc_ctrl;
    decoding_thread.decoding_data->depunc_ctrl = depunc_ctrl;
    decoding_thread.decoding_data->deintlr_ctrl = deintlr_ctrl;
    decoding_thread.decoding_data->r = 0;
    decoding_thread.decoding_data->snr_est = snr_est;
    decoding_thread.decoding_data->decoding_in = decoding_in[pusch_id];

    decoding_thread.segment_data = (segment_job_t*)malloc(sizeof(segment_job_t));
    decoding_thread.segment_data->mem_select = mem_select;
    decoding_thread.segment_data->mem_position = mem_position;
    decoding_thread.segment_data->tmp_position = tmp_position;
    decoding_thread.segment_data->empty_mem = empty_mem;
    decoding_thread.segment_data->r_offset = r_offset;
    decoding_thread.segment_data->ret_decoder = ret_decoder;

    rfnoc_recv_thread.recv_segment_data = (rfnoc_recv_job_t*)malloc(sizeof(rfnoc_recv_job_t));
    rfnoc_recv_thread.recv_segment_data->decoding_out = rfnoc_decoding_out[pusch_id];
    rfnoc_recv_thread.recv_segment_data->phy_vars_gNB = phy_vars_gNB;
    rfnoc_recv_thread.recv_segment_data->TB_parameters = TB_parameters;
    rfnoc_recv_thread.recv_segment_data->snr_est = snr_est;

    pthread_create(&decoding_threadID, NULL, rfnoc_decode_worker, &decoding_thread);
    pthread_create(&rfnoc_recv_threadID, NULL, rfnoc_recv_worker, &rfnoc_recv_thread);
    pthread_join(decoding_threadID, NULL);
    pthread_join(rfnoc_recv_threadID, NULL);
    
    if(rfnoc_recv_thread.recv_segment_data) free(rfnoc_recv_thread.recv_segment_data);
    if(decoding_thread.decoding_data) free(decoding_thread.decoding_data);
    if(decoding_thread.segment_data) free(decoding_thread.segment_data);

    if (harq_process->harq_to_be_cleared) {
      for (int r = 0; r < TB_parameters->C; r++) {
        harq_process->d_to_be_cleared[r] = true;
      }
      harq_process->harq_to_be_cleared = false;
    }
  }

  free(ldpc_ctrl);
  free(depunc_ctrl);
  free(deintlr_ctrl); 
  free(descramble_ctrl);  

  // ret_decoder = phy_vars_gNB->nrLDPC_coding_interface.nrLDPC_coding_decoder(&slot_parameters);

  // post decode
  for (uint8_t pusch_id = 0; pusch_id < nb_pusch; pusch_id++) {
    uint8_t ULSCH_id = ULSCH_ids[pusch_id];
    NR_gNB_ULSCH_t *ulsch = &phy_vars_gNB->ulsch[ULSCH_id];
    NR_UL_gNB_HARQ_t *harq_process = ulsch->harq_process;

    nrLDPC_TB_decoding_parameters_t *TB_parameters = &TBs[pusch_id];

    uint32_t offset = 0;
    for (int r = 0; r < TB_parameters->C; r++) {
      nrLDPC_segment_decoding_parameters_t nrLDPC_segment_decoding_parameters = TB_parameters->segments[r];
      // Copy c to b in case of decoding success
      if (nrLDPC_segment_decoding_parameters.decodeSuccess) {
        memcpy(harq_process->b + offset,
              rfnoc_decoding_out[pusch_id][r],
              (harq_process->K >> 3) - (harq_process->F >> 3) - ((harq_process->C > 1) ? 3 : 0));
        // for (int i = 0; i < (harq_process->K >> 3) - (harq_process->F >> 3) - ((harq_process->C > 1) ? 3 : 0); i++) {
        //   printf("rfnoc_decoding_out[%d][%d][%d]: %d\n", pusch_id, r, i, rfnoc_decoding_out[pusch_id][r][i]);
        // } 
        *TB_parameters->processedSegments = *TB_parameters->processedSegments + 1;
      } else {
        LOG_D(PHY, "uplink segment error %d/%d\n", r, harq_process->C);
        LOG_D(PHY, "ULSCH %d in error\n", ULSCH_id);
      }
      offset += ((harq_process->K >> 3) - (harq_process->F >> 3) - ((harq_process->C > 1) ? 3 : 0));
    }
  }

  for (int pusch_id = 0; pusch_id < nb_pusch; pusch_id++) {
    for (int r = 0; r < TBs[pusch_id].C; r++) {
      free(rfnoc_decoding_out[pusch_id][r]);
    } 
    free(decoding_in[pusch_id]);
    free(rfnoc_decoding_out[pusch_id]);
  }  
  free(rfnoc_decoding_out);
  free(decoding_in);

  return 0;
}