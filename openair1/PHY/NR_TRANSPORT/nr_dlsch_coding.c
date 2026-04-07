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

/*! \file PHY/NR_TRANSPORT/nr_dlsch_coding_slot.c
 * \brief Top-level routines for implementing LDPC-coded (DLSCH) transport channels from 38-212, 15.2
 */

#include "PHY/defs_gNB.h"
#include "PHY/CODING/coding_extern.h"
#include "PHY/CODING/coding_defs.h"
#include "PHY/CODING/lte_interleaver_inline.h"
#include "PHY/CODING/nrLDPC_coding/nrLDPC_coding_interface.h"
#include "PHY/CODING/nrLDPC_extern.h"
#include "PHY/NR_TRANSPORT/nr_transport_proto.h"
#include "PHY/NR_TRANSPORT/nr_transport_common_proto.h"
#include "PHY/NR_TRANSPORT/nr_dlsch.h"
#include "SCHED_NR/sched_nr.h"
#include "common/utils/LOG/vcd_signal_dumper.h"
#include "common/utils/LOG/log.h"
#include "common/utils/nr/nr_common.h"
#include <syscall.h>
#include <openair2/UTIL/OPT/opt.h>
#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "radio/USRP/rfnoc_coding.hpp"

#define NUM_OF_REGISTER 6 

// #define DEBUG_DLSCH_CODING
// #define DEBUG_DLSCH_FREE 1

uint8_t rnti267[23] = {0x80,0x64,0x00,0x30,0x2E,0x63,0x16,0x64,0x7C,0x00,0x40,0x5B,
                       0x83,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};


static const uint8_t index_k0[2][4] = {{0, 17, 33, 56}, {0, 13, 25, 43}};

void nrDLSCH_coding_LPI(unsigned char* output,
                        PHY_VARS_gNB* gNB,
                        nrLDPC_TB_encoding_parameters_t* impp,
                        int E,
                        intlr_ctrl_params* intlr_ctrl,
                        int seg_idx)
{
  int num_of_in_samples = (int)ceil((float)impp->K / RFNOC_PKG_BIT_LEN);
  uint32_t* coding_in = (uint32_t*)malloc(num_of_in_samples * sizeof(uint32_t));
  int num_of_out_samples = intlr_ctrl->input_len;
  uint8_t* coding_out = (uint8_t*)malloc(num_of_out_samples * RFNOC_PKG_BIT_LEN * sizeof(uint8_t));

  if (coding_in == NULL || coding_out == NULL) {
    fprintf(stderr, "Memory allocation failed!\n");
    exit(EXIT_FAILURE);
  }

  memset(coding_in, 0, num_of_in_samples * sizeof(uint32_t));
  memset(coding_out, 0, num_of_out_samples * RFNOC_PKG_BIT_LEN * sizeof(uint8_t));

  for (int i = 0, j = 0; i < (int)ceil((float)impp->K / 8); i+=RFNOC_BYTE_SIZE, j++) {
    coding_in[j] = rfnoc_ldpc_in_formatter(impp->segments[seg_idx].c + i);
  }

  rfnoc_nr_encoder_LPI(gNB->r, coding_in, coding_out, num_of_in_samples, num_of_out_samples);
  memcpy(output, coding_out, E * sizeof(uint8_t));

  free(coding_in);
  free(coding_out);
}

void nrDLSCH_coding_LPIS(uint32_t* output,
                         PHY_VARS_gNB* gNB,
                         nrLDPC_TB_encoding_parameters_t* impp,
                         intlr_ctrl_params* intlr_ctrl,
                         uint32_t* user_regs,
                         int seg_idx)
{
  int num_of_in_samples = (int)ceil((float)impp->K / RFNOC_PKG_BIT_LEN) + NUM_OF_REGISTER;
  // int num_of_in_samples = (int)ceil((float)impp->K / RFNOC_PKG_BIT_LEN);
  uint32_t* coding_in = (uint32_t*)malloc(num_of_in_samples * sizeof(uint32_t));
  int num_of_out_samples = intlr_ctrl->input_len;
  uint32_t* coding_out = (uint32_t*)malloc(num_of_out_samples * sizeof(uint32_t));

  if (coding_in == NULL || coding_out == NULL) {
    fprintf(stderr, "Memory allocation failed!\n");
    exit(EXIT_FAILURE);
  }

  memset(coding_in, 0, num_of_in_samples * sizeof(uint32_t));
  memset(coding_out, 0, num_of_out_samples * sizeof(uint32_t));

  memcpy(coding_in, user_regs, NUM_OF_REGISTER * sizeof(uint32_t));

  for (int i = 0, j = 0; i < (int)ceil((float)impp->K / 8); i+=RFNOC_BYTE_SIZE, j++) {
    coding_in[j+NUM_OF_REGISTER] = rfnoc_ldpc_in_formatter(impp->segments[seg_idx].c + i);
    // coding_in[j] = rfnoc_ldpc_in_formatter(impp->segments[seg_idx].c + i);
    // printf("DIN %08X\n", coding_in[j]);
  }

  rfnoc_nr_encoder_LPIS(gNB->r, coding_in, coding_out, num_of_in_samples, num_of_out_samples);
  memcpy(output, coding_out, num_of_out_samples * sizeof(uint32_t));

  free(coding_in);
  free(coding_out);
}

uint32_t generate_ldpc_user_reg(ldpc_ctrl_params* ctrl, nrLDPC_TB_encoding_parameters_t* impp) {
  ctrl->mb = impp->BG == 1 ? 2+((BG1_LEN*impp->Z - impp->K) / impp->Z) :
                             2+((BG2_LEN*impp->Z - impp->K) / impp->Z);
  if (impp->BG == 1 && impp->Kb == 22)
    ctrl->bg = 0;
  else
    ctrl->bg = 1;

  z_to_zset(ctrl, impp->Z); 

  ctrl->pkg_size = (int)ceil((double)impp->K /  RFNOC_PKG_BIT_LEN) - 1;
  
  uint32_t user_reg = (ctrl->mb << 26) |
                      (ctrl->bg << 23) |
                      (ctrl->z_set << 20) |
                      (ctrl->z_j << 17) |
                      (0 << 9) |
                      (ctrl->pkg_size);
  
  //  printf("\nmb: %d, bg: %d, z_set: %d, z_j: %d, pkg_size: %d\n", ctrl->mb, 
  //                                                                 ctrl->bg, 
  //                                                                 ctrl->z_set, 
  //                                                                 ctrl->z_j, 
  //                                                                 ctrl->pkg_size);                  
  
  // printf("LDPC_USER_REG  %08X\n", user_reg);
  return user_reg;
}

uint32_t generate_punc_user_reg(punc_ctrl_params* ctrl, 
                                nrLDPC_TB_encoding_parameters_t* impp,
                                uint8_t reg_idx,
                                int num_of_layers,
                                int seg_idx) {
  
  int Kp = impp->K - impp->F;
  uint32_t user_reg = 0;
  switch (reg_idx)
  {
    case 0:
      ctrl->reg0.reg_msb = 0;
      ctrl->reg0.reserved = 0;
      ctrl->reg0.buff_size = (int)ceil((float)((impp->BG == 1) ? BG1_LEN : BG2_LEN)*impp->Z / RFNOC_PKG_BIT_LEN);
      ctrl->reg0.reg_lsb = 0;
      ctrl->reg0.mem_read_start = get_k0(impp);
      
      //  printf("Buff Size: %d, k0: %d\n", ctrl->reg0.buff_size, ctrl->reg0.mem_read_start);

      user_reg = ( (ctrl->reg0.reg_msb << 31)
                 | (ctrl->reg0.reserved << 26)
                 | (ctrl->reg0.buff_size << 16)
                 | (ctrl->reg0.reg_lsb << 15)
                 | (ctrl->reg0.mem_read_start << 0) );
      
      // printf("PUNC_USER_REG%d  %08X\n", reg_idx, user_reg);
      return user_reg;

    case 1:
      ctrl->reg1.reg_msb = 0;
      ctrl->reg1.null_addr_start = Kp - (2*impp->Z);
      ctrl->reg1.reg_lsb = 1;
      ctrl->reg1.null_addr_inc = impp->F;
      
      //  printf("K: %d, K': %d, F: %d\n", impp->K, Kp, ctrl->reg1.null_addr_inc);

      user_reg = ( (ctrl->reg1.reg_msb << 31)
                 | (ctrl->reg1.null_addr_start << 16)
                 | (ctrl->reg1.reg_lsb << 15)
                 | (ctrl->reg1.null_addr_inc << 0) );

      // printf("PUNC_USER_REG%d  %08X\n", reg_idx, user_reg);
      return user_reg;

    case 2:
      ctrl->reg2.reg_msb = 1;
      ctrl->reg2.output_len = nr_get_E(impp->G, impp->C, impp->Qm, num_of_layers, seg_idx);
      ctrl->reg2.reg_lsb = 0;
      ctrl->reg2.block_num = impp->C;
        
      //  printf("E: %d, Segment Number: %d\n", ctrl->reg2.output_len, ctrl->reg2.block_num);

      user_reg = ( (ctrl->reg2.reg_msb << 31)
                 | (ctrl->reg2.output_len << 16)
                 | (ctrl->reg2.reg_lsb << 15)
                 | (ctrl->reg2.block_num << 0) );

      // printf("PUNC_USER_REG%d  %08X\n", reg_idx, user_reg);
      return user_reg;

    default:
      return 0;
  } 
}

uint32_t generate_intlr_user_reg(intlr_ctrl_params* ctrl, 
                                 nrLDPC_TB_encoding_parameters_t* impp,
                                 int num_of_layers,
                                 int seg_idx) {
  
  int E = nr_get_E(impp->G, impp->C, impp->Qm, num_of_layers, seg_idx);
  ctrl->reserved = 0;
  ctrl->mem_block_len = E / impp->Qm;
  ctrl->input_len = (int)(ceil((float)(E) / RFNOC_PKG_BIT_LEN));
  ctrl->mod_order = impp->Qm;

  //  printf("E: %d, Qm: %d, Block Len: %d, Input Len: %d\n", E, impp->Qm, ctrl->mem_block_len, ctrl->input_len);

  uint32_t user_reg = ( (ctrl->reserved << 31)
                      | (ctrl->mem_block_len << 17)
                      | (ctrl->input_len << 4)
                      | (ctrl->mod_order << 0) );

  // printf("INTLR_USER_REG  %08X\n", user_reg);
  return user_reg;
}

uint32_t generate_scramble_user_reg(scramble_ctrl_params* ctrl,
                                    nfapi_nr_dl_tti_pdsch_pdu_rel15_t* rel15,
                                    int16_t num_of_blocks) 
{
  
  //  printf("n_RNTI: %d, q: %d, Nid: %d, # Block: %d\n", rel15->rnti, 
  //                                                      rel15->NrOfCodewords,  
  //                                                      rel15->dataScramblingId,
  //                                                      num_of_blocks);
  
  ctrl->n_RNTI = rel15->rnti;
  ctrl->q = rel15->NrOfCodewords - 1;
  ctrl->Nid = rel15->dataScramblingId;
  ctrl->reserved = 0;
  ctrl->num_of_blocks = num_of_blocks;

  uint32_t user_reg = ( (ctrl->n_RNTI        << 16)
                      | (ctrl->q             << 15)
                      | (ctrl->Nid           << 5)
                      | (ctrl->reserved      << 3)
                      | (ctrl->num_of_blocks << 0) );

  // printf("SCRAMBLE_USER_REG  %08X\n", user_reg);
  return user_reg;
}

bool is_in_array(int value, const int *arr, int size) {
  for (int i = 0; i < size; i++) {
      if (arr[i] == value) {
          return true;
      }
  }
  return false;
}

void z_to_zset(ldpc_ctrl_params* ctrl, int Z) {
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

uint32_t get_k0(nrLDPC_TB_encoding_parameters_t* impp) {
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

void free_gNB_dlsch(NR_gNB_DLSCH_t *dlsch, uint16_t N_RB, const NR_DL_FRAME_PARMS *frame_parms)
{
  int max_layers = (frame_parms->nb_antennas_tx < NR_MAX_NB_LAYERS) ? frame_parms->nb_antennas_tx : NR_MAX_NB_LAYERS;
  uint16_t a_segments = MAX_NUM_NR_DLSCH_SEGMENTS_PER_LAYER * max_layers;

  if (N_RB != 273) {
    a_segments = a_segments * N_RB;
    a_segments = a_segments / 273 + 1;
  }

  NR_DL_gNB_HARQ_t *harq = &dlsch->harq_process;
  if (harq->b) {
    free16(harq->b, a_segments * 1056);
    harq->b = NULL;
  }
  if (harq->f) {
    free16(harq->f, N_RB * NR_SYMBOLS_PER_SLOT * NR_NB_SC_PER_RB * 8 * NR_MAX_NB_LAYERS);
    harq->f = NULL;
  }
  for (int r = 0; r < a_segments; r++) {
    free(harq->c[r]);
    harq->c[r] = NULL;
  }
  free(harq->c);
}

NR_gNB_DLSCH_t new_gNB_dlsch(NR_DL_FRAME_PARMS *frame_parms, uint16_t N_RB)
{
  int max_layers = (frame_parms->nb_antennas_tx < NR_MAX_NB_LAYERS) ? frame_parms->nb_antennas_tx : NR_MAX_NB_LAYERS;
  uint16_t a_segments = MAX_NUM_NR_DLSCH_SEGMENTS_PER_LAYER * max_layers; // number of segments to be allocated

  if (N_RB != 273) {
    a_segments = a_segments * N_RB;
    a_segments = a_segments / 273 + 1;
  }

  LOG_D(PHY, "Allocating %d segments (MAX %d, N_PRB %d)\n", a_segments, MAX_NUM_NR_DLSCH_SEGMENTS_PER_LAYER, N_RB);
  uint32_t dlsch_bytes = a_segments * 1056; // allocated bytes per segment
  NR_gNB_DLSCH_t dlsch;

  NR_DL_gNB_HARQ_t *harq = &dlsch.harq_process;
  bzero(harq, sizeof(NR_DL_gNB_HARQ_t));
  harq->b = malloc16(dlsch_bytes);
  AssertFatal(harq->b, "cannot allocate memory for harq->b\n");
  bzero(harq->b, dlsch_bytes);

  harq->c = (uint8_t **)malloc16(a_segments * sizeof(uint8_t *));
  for (int r = 0; r < a_segments; r++) {
    // account for filler in first segment and CRCs for multiple segment case
    // [hna] 8448 is the maximum CB size in NR
    //       68*348 = 68*(maximum size of Zc)
    //       In section 5.3.2 in 38.212, the for loop is up to N + 2*Zc (maximum size of N is 66*Zc, therefore 68*Zc)
    harq->c[r] = malloc16(8448);
    AssertFatal(harq->c[r], "cannot allocate harq->c[%d]\n", r);
    bzero(harq->c[r], 8448);
  }

  harq->f = malloc16(N_RB * NR_SYMBOLS_PER_SLOT * NR_NB_SC_PER_RB * 8 * NR_MAX_NB_LAYERS);
  AssertFatal(harq->f, "cannot allocate harq->f\n");
  bzero(harq->f, N_RB * NR_SYMBOLS_PER_SLOT * NR_NB_SC_PER_RB * 8 * NR_MAX_NB_LAYERS);

  return (dlsch);
}

int nr_dlsch_encoding(PHY_VARS_gNB *gNB,
                      processingData_L1tx_t *msgTx,
                      int frame,
                      uint8_t slot,
                      NR_DL_FRAME_PARMS *frame_parms,
                      void *output,
                      time_stats_t *tinput,
                      time_stats_t *tprep,
                      time_stats_t *tparity,
                      time_stats_t *toutput,
                      time_stats_t *dlsch_rate_matching_stats,
                      time_stats_t *dlsch_interleaving_stats,
                      time_stats_t *dlsch_segmentation_stats,
                      size_t size_output)
{
  VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_gNB_DLSCH_ENCODING, VCD_FUNCTION_IN);

#ifndef OAI_CODING 
  ldpc_ctrl_params *ldpc_ctrl = malloc(sizeof(ldpc_ctrl_params));
  if (ldpc_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }

   punc_ctrl_params *punc_ctrl = malloc(sizeof(punc_ctrl_params));
   if (punc_ctrl == NULL) {
     perror("malloc");
     exit(EXIT_FAILURE);
   }

  intlr_ctrl_params *intlr_ctrl = malloc(sizeof(intlr_ctrl_params));
  if (intlr_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }

  scramble_ctrl_params *scramble_ctrl = malloc(sizeof(scramble_ctrl_params));
  if (scramble_ctrl == NULL) {
    perror("malloc");
    exit(EXIT_FAILURE);
  }

  uint32_t *user_regs = malloc(sizeof(uint32_t) * NUM_OF_REGISTER);
#endif  
  
  nrLDPC_TB_encoding_parameters_t TBs[msgTx->num_pdsch_slot];
  memset(TBs, 0, sizeof(TBs));
  nrLDPC_slot_encoding_parameters_t slot_parameters = {.frame = frame,
                                                       .slot = slot,
                                                       .nb_TBs = msgTx->num_pdsch_slot,
                                                       .threadPool = &gNB->threadPool,
                                                       .tinput = tinput,
                                                       .tprep = tprep,
                                                       .tparity = tparity,
                                                       .toutput = toutput,
                                                       .TBs = TBs};

  int num_segments = 0;

  for (int dlsch_id = 0; dlsch_id < msgTx->num_pdsch_slot; dlsch_id++) {
    NR_gNB_DLSCH_t *dlsch = msgTx->dlsch[dlsch_id];

    NR_DL_gNB_HARQ_t *harq = &dlsch->harq_process;
    unsigned int crc = 1;
    nfapi_nr_dl_tti_pdsch_pdu_rel15_t *rel15 = &harq->pdsch_pdu.pdsch_pdu_rel15;
    uint32_t A = rel15->TBSize[0] << 3;
    unsigned char *a = harq->pdu;
    if (rel15->rnti != SI_RNTI) {
      ws_trace_t tmp = {.nr = true,
                        .direction = DIRECTION_DOWNLINK,
                        .pdu_buffer = a,
                        .pdu_buffer_size = rel15->TBSize[0],
                        .ueid = 0,
                        .rntiType = WS_C_RNTI,
                        .rnti = rel15->rnti,
                        .sysFrame = frame,
                        .subframe = slot,
                        .harq_pid = 0, // difficult to find the harq pid here
                        .oob_event = 0,
                        .oob_event_value = 0};
      trace_pdu(&tmp);
    }

    NR_gNB_PHY_STATS_t *phy_stats = NULL;
    if (rel15->rnti != 0xFFFF)
      phy_stats = get_phy_stats(gNB, rel15->rnti);

    if (phy_stats) {
      phy_stats->frame = frame;
      phy_stats->dlsch_stats.total_bytes_tx += rel15->TBSize[0];
      phy_stats->dlsch_stats.current_RI = rel15->nrOfLayers;
      phy_stats->dlsch_stats.current_Qm = rel15->qamModOrder[0];   
    }

    int max_bytes = MAX_NUM_NR_DLSCH_SEGMENTS_PER_LAYER * rel15->nrOfLayers * 1056;
    int B;
    if (A > NR_MAX_PDSCH_TBS) {
      // Add 24-bit crc (polynomial A) to payload
      crc = crc24a(a, A) >> 8;
      a[A >> 3] = ((uint8_t *)&crc)[2];
      a[1 + (A >> 3)] = ((uint8_t *)&crc)[1];
      a[2 + (A >> 3)] = ((uint8_t *)&crc)[0];
      // printf("CRC %x (A %d)\n",crc,A);
      // printf("a0 %d a1 %d a2 %d\n", a[A>>3], a[1+(A>>3)], a[2+(A>>3)]);
      B = A + 24;
      //    harq->b = a;
      AssertFatal((A / 8) + 4 <= max_bytes, "A %d is too big (A/8+4 = %d > %d)\n", A, (A / 8) + 4, max_bytes);
      memcpy(harq->b, a, (A / 8) + 4); // why is this +4 if the CRC is only 3 bytes?
    } else {
      // Add 16-bit crc (polynomial A) to payload
      crc = crc16(a, A) >> 16;
      a[A >> 3] = ((uint8_t *)&crc)[1];
      a[1 + (A >> 3)] = ((uint8_t *)&crc)[0];
      // printf("CRC %x (A %d)\n",crc,A);
      // printf("a0 %d a1 %d \n", a[A>>3], a[1+(A>>3)]);
      B = A + 16;
      //    harq->b = a;
      AssertFatal((A / 8) + 3 <= max_bytes, "A %d is too big (A/8+3 = %d > %d)\n", A, (A / 8) + 3, max_bytes);
      memcpy(harq->b, a, (A / 8) + 3); // using 3 bytes to mimic the case of 24 bit crc
    }

    nrLDPC_TB_encoding_parameters_t *TB_parameters = &TBs[dlsch_id];

    // The harq_pid is not unique among the active HARQ processes in the instance so we use dlsch_id instead
    TB_parameters->harq_unique_pid = dlsch_id;
    TB_parameters->BG = rel15->maintenance_parms_v3.ldpcBaseGraph;
    TB_parameters->Z = harq->Z;
    TB_parameters->A = A;
    start_meas(dlsch_segmentation_stats);
    TB_parameters->Kb = nr_segmentation(harq->b,
                                        harq->c,
                                        B,
                                        &TB_parameters->C,
                                        &TB_parameters->K,
                                        &TB_parameters->Z,
                                        &TB_parameters->F,
                                        TB_parameters->BG);
    stop_meas(dlsch_segmentation_stats);

    if (TB_parameters->C > MAX_NUM_NR_DLSCH_SEGMENTS_PER_LAYER * rel15->nrOfLayers) {
      LOG_E(PHY, "nr_segmentation.c: too many segments %d, B %d\n", TB_parameters->C, B);
      return (-1);
    }
    num_segments += TB_parameters->C;
  }
    
  nrLDPC_segment_encoding_parameters_t segments[num_segments];
  memset(segments, 0, sizeof(segments));
  size_t segments_offset = 0;
  size_t dlsch_offset = 0;  
  for (int dlsch_id = 0; dlsch_id < msgTx->num_pdsch_slot; dlsch_id++) {
    NR_gNB_DLSCH_t *dlsch = msgTx->dlsch[dlsch_id];
    NR_DL_gNB_HARQ_t *harq = &dlsch->harq_process;
    nfapi_nr_dl_tti_pdsch_pdu_rel15_t *rel15 = &harq->pdsch_pdu.pdsch_pdu_rel15;
    nrLDPC_TB_encoding_parameters_t *TB_parameters = &TBs[dlsch_id];

    TB_parameters->nb_rb = rel15->rbSize;
    TB_parameters->Qm = rel15->qamModOrder[0];
    TB_parameters->mcs = rel15->mcsIndex[0];
    TB_parameters->nb_layers = rel15->nrOfLayers;
    TB_parameters->rv_index = rel15->rvIndex[0];
    TB_parameters->G = nr_get_G(rel15->rbSize,
                                rel15->NrOfSymbols,
                                rel15->numDmrsCdmGrpsNoData * (rel15->dmrsConfigType == NFAPI_NR_DMRS_TYPE1 ? 6 : 4),
                                get_num_dmrs(rel15->dlDmrsSymbPos),
                                harq->unav_res,
                                rel15->qamModOrder[0],
                                rel15->nrOfLayers);
    TB_parameters->tbslbrm = rel15->maintenance_parms_v3.tbSizeLbrmBytes;
    TB_parameters->segments = &segments[segments_offset];

    size_t r_offset = 0;
    for (int r = 0; r < TB_parameters->C; r++) {
      nrLDPC_segment_encoding_parameters_t *segment_parameters = &TB_parameters->segments[r];
      segment_parameters->c = harq->c[r];
      segment_parameters->E = nr_get_E(TB_parameters->G, TB_parameters->C, TB_parameters->Qm, 1, r);

#ifndef OAI_CODING  
      int8_t reg_offset = 0;    
    // uint32_t peek_ldpc_user_reg = set_ldpc_user_reg(gNB->r, 
    //                                                 generate_ldpc_user_reg(ldpc_ctrl, 
    //                                                                       &slot_parameters.TBs[dlsch_id]));
    // (void)peek_ldpc_user_reg;
    // for (int i = 0; i < NUM_OF_PUNC_REG; ++i) {
    //   uint32_t punc_user_reg = set_punc_user_reg(gNB->r, 
    //                                             generate_punc_user_reg(punc_ctrl, 
    //                                                                     &slot_parameters.TBs[dlsch_id],
    //                                                                     i, 
    //                                                                     rel15->nrOfLayers, 
    //                                                                     r));
    //   (void)punc_user_reg;
    // }
    // uint32_t intlr_user_reg = set_intlr_user_reg(gNB->r, 
    //                                             generate_intlr_user_reg(intlr_ctrl, 
    //                                                                     &slot_parameters.TBs[dlsch_id],
    //                                                                     rel15->nrOfLayers,
    //                                                                     r));
    // (void)intlr_user_reg;
    // uint32_t scramble_user_reg = set_scramble_user_reg(gNB->r, 
    //                                                   generate_scramble_user_reg(scramble_ctrl, 
    //                                                                               rel15, 
    //                                                                               TB_parameters->C));
    // (void)scramble_user_reg;
    user_regs[reg_offset++] = generate_ldpc_user_reg(ldpc_ctrl, &slot_parameters.TBs[dlsch_id]);
    for (int i = 0; i < NUM_OF_PUNC_REG; ++i) {
      user_regs[reg_offset++] = generate_punc_user_reg(punc_ctrl, 
                                                       &slot_parameters.TBs[dlsch_id],
                                                       i, 
                                                       rel15->nrOfLayers, 
                                                       r);
    } 
    user_regs[reg_offset++] = generate_intlr_user_reg(intlr_ctrl, 
                                                      &slot_parameters.TBs[dlsch_id],
                                                      rel15->nrOfLayers,
                                                      r);
    user_regs[reg_offset++] =  generate_scramble_user_reg(scramble_ctrl, 
                                                          rel15, 
                                                          TB_parameters->C);
    #ifdef LPI
      segment_parameters->output = &((uint8_t*)output)[dlsch_offset + r_offset];
      nrDLSCH_coding_LPI(segment_parameters->output, 
                        gNB,
                        slot_parameters.TBs,
                        segment_parameters->E,
                        intlr_ctrl,
                        r);
    #elif defined(LPIS) 
      nrDLSCH_coding_LPIS(&((uint32_t*)output)[dlsch_offset + r_offset], 
                          gNB,
                          &slot_parameters.TBs[dlsch_id],
                          intlr_ctrl,
                          user_regs,
                          r);
      // uint32_t output_LPIS[size_output] __attribute__((aligned(64)));
      // bzero(output_LPIS, size_output);
      // nrDLSCH_coding_LPIS(&((uint32_t*)output_LPIS)[dlsch_offset + r_offset], 
      //                     gNB,
      //                     &slot_parameters.TBs[dlsch_id],
      //                     intlr_ctrl,
      //                     r);
    #endif 
#endif 
#ifdef OAI_CODING 
      reset_meas(&segment_parameters->ts_interleave);
      reset_meas(&segment_parameters->ts_rate_match);
      reset_meas(&segment_parameters->ts_ldpc_encode);
      segment_parameters->output = &output[dlsch_offset + r_offset];
#endif 
      r_offset += segment_parameters->E;
    }

    segments_offset += TB_parameters->C;
    const size_t dlsch_size = rel15->rbSize * NR_SYMBOLS_PER_SLOT * NR_NB_SC_PER_RB * rel15->qamModOrder[0] * rel15->nrOfLayers;
    dlsch_offset += ceil_mod(dlsch_size, 64);
  }

#ifndef OAI_CODING 
  free(ldpc_ctrl);
  free(punc_ctrl);
  free(intlr_ctrl);   
  free(scramble_ctrl);
  free(user_regs);
 #endif 

#ifdef OAI_CODING    
  gNB->nrLDPC_coding_interface.nrLDPC_coding_encoder(&slot_parameters);
#endif


  for (int dlsch_id = 0; dlsch_id < msgTx->num_pdsch_slot; dlsch_id++) {
    nrLDPC_TB_encoding_parameters_t *TB_parameters = &TBs[dlsch_id];
    for (int r = 0; r < TB_parameters->C; r++) {
      nrLDPC_segment_encoding_parameters_t *segment_parameters = &TB_parameters->segments[r];
      merge_meas(dlsch_interleaving_stats, &segment_parameters->ts_interleave);
      merge_meas(dlsch_rate_matching_stats, &segment_parameters->ts_rate_match);
     // merge_meas(, &segment_parameters->ts_ldpc_encode);
    }
  }

  VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_gNB_DLSCH_ENCODING, VCD_FUNCTION_OUT);
  return 0;
}