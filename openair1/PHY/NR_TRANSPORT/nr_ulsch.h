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

/*! \file PHY/NR_TRANSPORT/nr_ulsch.h
* \brief functions used for PUSCH/ULSCH physical and transport channels for gNB
* \author Ahmed Hussein
* \date 2019
* \version 0.1
* \company Fraunhofer IIS
* \email: ahmed.hussein@iis.fraunhofer.de
* \note
* \warning
*/

#ifndef NR_ULSCH_H_
#define NR_ULSCH_H_

#include "PHY/defs_gNB.h"
#include "common/utils/threadPool/thread-pool.h"

#define NUM_OF_MEMORY 16
#define NUMBER_FRAMES_PHY_UE_INACTIVE 10
#define RFNOC_LLR 

#define NUM_OF_SCRAMBLE_REG 2

typedef struct {
  int snr_est;
  int reserved_msb; 
  int num_of_symbol;
  int num_of_blocks;
  int mod_order;
  int reserved_lsb; 
} llr_est_ctrl_params;

typedef struct {
  int n_RNTI;
  int q;
  int Nid;
  int num_of_segments;
  int reserved;
} descramble_reg0_ctrl_params;

typedef struct {
  int reserved_lsb;
  int reserved_msb;
  int num_of_pkg;
  int E;
} descramble_reg1_ctrl_params;

typedef struct {                                        
  descramble_reg0_ctrl_params reg0;   
  descramble_reg1_ctrl_params reg1;    
} descramble_ctrl_params; 

typedef struct {
  int reserved_msb;
  int mem_block_len;
  int reserved_lsb;
  int num_of_blocks;
  int mod_order;
} deintlr_ctrl_params;

typedef struct {                      
  int reg_msb;
  int buff_size_reg;   
  int buff_size_rem;          
  int reg_lsb;            
  int mem_write_start;                                  
} depunc_reg0_ctrl_params; 
                                                
typedef struct {                      
  int reg_msb;
  int null_addr_start;             
  int reg_lsb;            
  int null_addr_inc;                                 
} depunc_reg1_ctrl_params; 

typedef struct {                      
  int reg_msb;
  int reserved;
  int k0_gt0_flag;
  int mem_clear;
  int null_addr_end;             
  int reg_lsb;       
  int mem_select;
  int harq_retransmit;
  int lifting_factor;                                   
} depunc_reg2_ctrl_params;  

typedef struct {                                        
  depunc_reg0_ctrl_params reg0;   
  depunc_reg1_ctrl_params reg1;   
  depunc_reg2_ctrl_params reg2;   
} depunc_ctrl_params; 

typedef struct {
  int mb;
  int bg;
  int z_set;
  int z_j;
  int reserved;
  int LLR_scale;
  int pkg_size;
} ldpc_de_ctrl_params;

typedef struct {
  int r;

  float snr_est;

  uint8_t pusch_id;
  uint8_t ULSCH_id;

  nrLDPC_TB_decoding_parameters_t* TB_parameters;
  PHY_VARS_gNB* phy_vars_gNB;

  llr_est_ctrl_params *llr_est_ctrl;
  descramble_ctrl_params *descramble_ctrl;
  ldpc_de_ctrl_params *ldpc_ctrl;
  depunc_ctrl_params *depunc_ctrl;
  deintlr_ctrl_params *deintlr_ctrl;

  int32_t** decoding_in;
} decoding_job_t;

typedef struct {
  uint32_t r_offset;

  int mem_select;
  uint16_t* mem_position;
  uint16_t* tmp_position;
  int* empty_mem;

  int ret_decoder;

} segment_job_t; 

typedef struct {
  nrLDPC_TB_decoding_parameters_t* TB_parameters;
  PHY_VARS_gNB* phy_vars_gNB;
  uint8_t** decoding_out;
  float snr_est;
} rfnoc_recv_job_t;

typedef struct {         
  segment_job_t* segment_data;
  decoding_job_t* decoding_data;
} decoding_t;

typedef struct {           
  rfnoc_recv_job_t* recv_segment_data;
} rfnoc_recv_t;


void free_gNB_ulsch(NR_gNB_ULSCH_t *ulsch, uint16_t N_RB_UL);

NR_gNB_ULSCH_t new_gNB_ulsch(uint8_t max_ldpc_iterations, uint16_t N_RB_UL);

/*! \brief Perform PUSCH decoding for the whole current received TTI. TS 38.212 V15.4.0 subclause 6.2
  @param phy_vars_gNB, Pointer to PHY data structure for gNB
  @param frame_parms, Pointer to frame descriptor structure
  @param frame, current received frame
  @param nr_tti_rx, current received TTI
  @param G
  @param ULSCH_ids, array of ULSCH ids
  @param nb_pusch, number of uplink shared channels
*/

int nr_ulsch_decoding(PHY_VARS_gNB *phy_vars_gNB,
                      NR_DL_FRAME_PARMS *frame_parms,
                      uint32_t frame,
                      uint8_t nr_tti_rx,
                      uint32_t *G,
                      uint8_t *ULSCH_ids,
                      int nb_pusch,
                      int mem_select,
                      uint16_t *mem_position,
                      int* empty_mem);

/*! \brief Perform PUSCH unscrambling. TS 38.211 V15.4.0 subclause 6.3.1.1
  @param llr, Pointer to llr bits
  @param size, length of llr bits
  @param q, codeword index (0,1)
  @param Nid, cell id
  @param n_RNTI, CRNTI
*/

void nr_ulsch_unscrambling(int16_t* llr, uint32_t size, uint32_t Nid, uint32_t n_RNTI);

void nr_ulsch_layer_demapping(int16_t *llr_cw, uint8_t Nl, uint8_t mod_order, uint32_t length, int16_t **llr_layers);

void dump_pusch_stats(FILE *fd,PHY_VARS_gNB *gNB);

void dump_nr_I0_stats(FILE *fd,PHY_VARS_gNB *gNB);

NR_gNB_SCH_STATS_t *get_ulsch_stats(PHY_VARS_gNB *gNB,NR_gNB_ULSCH_t *ulsch);

#endif /* NR_ULSCH_H_ */
