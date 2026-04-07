/*
 * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The OpenAirInterface Software Alliance licenses this file to You under
 * the OAI Public License, Version 1.1  (the "License"); you may not use this file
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

/*! \file nr_dlsch.h
 * \brief data structures for PDSCH/DLSCH/PUSCH/ULSCH physical and transport channel descriptors (TX/RX)
 * \author R. Knopp
 * \date 2011
 * \version 0.1
 * \company Eurecom
 * \email: raymond.knopp@eurecom.fr, florian.kaltenberger@eurecom.fr, oscar.tonelli@yahoo.it
 * \note
 * \warning
 */

#ifndef __NR_DLSCH__H
#define __NR_DLSCH__H

#include "PHY/defs_gNB.h"

void nr_fill_dlsch_dl_tti_req(processingData_L1tx_t *msgTx, nfapi_nr_dl_tti_pdsch_pdu *pdsch_pdu);
void nr_fill_dlsch_tx_req(processingData_L1tx_t *msgTx, int idx, uint8_t *sdu);

void nr_generate_pdsch(processingData_L1tx_t *msgTx,
                       int frame,
                       int slot);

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
                      size_t size_output);

void dump_pdsch_stats(FILE *fd,PHY_VARS_gNB *gNB);

#define RFNOC_MAX_NUM_PKG 2000 
#define RFNOC_PKG_BIT_LEN 32
#define LLR_BIT_LEN 16 
#define BYTE_PER_BIT 8
#define RFNOC_BYTE_SIZE 4
#define BG1_LEN 66
#define BG2_LEN 50
#define NUM_OF_SCRAMBLE_REG 2
#define NUM_OF_PUNC_REG 3

// #define LPI
// #define LPIS
#if defined(LPI) || defined(LPIS) 
  #define RFNOC_CODING  
#else
  #define OAI_CODING
#endif

typedef struct {
  int mb;
  int bg;
  int z_set;
  int z_j;
  int reserved;
  int LLR_scale;
  int pkg_size;
} ldpc_ctrl_params;

typedef struct {                      
  int reg_msb;
  int reserved;
  int buff_size;             
  int reg_lsb;            
  int mem_read_start;                                  
} punc_reg0_ctrl_params; 
                                                
typedef struct {                      
  int reg_msb;
  int null_addr_start;             
  int reg_lsb;            
  int null_addr_inc;                                 
} punc_reg1_ctrl_params; 

typedef struct {                      
  int reg_msb;
  int output_len;             
  int reg_lsb;            
  int block_num;                                   
} punc_reg2_ctrl_params;  

typedef struct {                                        
  punc_reg0_ctrl_params reg0;   
  punc_reg1_ctrl_params reg1;   
  punc_reg2_ctrl_params reg2;   
} punc_ctrl_params;       

typedef struct {
  int reserved;
  int mem_block_len;
  int input_len;
  int mod_order;
} intlr_ctrl_params;

typedef struct {
  int n_RNTI;
  int q;
  int Nid;
  int reserved;
  int num_of_blocks;
} scramble_ctrl_params;

uint32_t generate_ldpc_user_reg(ldpc_ctrl_params* ldpc_ctrl, nrLDPC_TB_encoding_parameters_t* impp);
uint32_t generate_punc_user_reg(punc_ctrl_params* punc_ctrl,
                                nrLDPC_TB_encoding_parameters_t* impp,
                                uint8_t reg_idx,
                                int num_of_layers,
                                int seg_idx);
uint32_t generate_intlr_user_reg(intlr_ctrl_params* ctrl,
                                 nrLDPC_TB_encoding_parameters_t* impp,
                                 int num_of_layers,
                                 int seg_idx);
uint32_t generate_scramble_user_reg(scramble_ctrl_params* ctrl,
                                    nfapi_nr_dl_tti_pdsch_pdu_rel15_t* rel15,
                                    int16_t num_of_blocks);
bool is_in_array(int value, const int *arr, int size);
void z_to_zset(ldpc_ctrl_params* ctrl, int Z);
uint32_t get_k0(nrLDPC_TB_encoding_parameters_t* impp);

void nrDLSCH_coding_LPI(unsigned char* output,
                        PHY_VARS_gNB* gNB,
                        nrLDPC_TB_encoding_parameters_t* impp,
                        int E,
                        intlr_ctrl_params* intlr_ctrl,
                        int seg_idx);

void nrDLSCH_coding_LPIS(uint32_t* output,
                         PHY_VARS_gNB* gNB,
                         nrLDPC_TB_encoding_parameters_t* impp,
                         intlr_ctrl_params* intlr_ctrl,
                         uint32_t* user_regs,
                         int seg_idx);
#endif
