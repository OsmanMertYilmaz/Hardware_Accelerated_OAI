#ifndef RFNOC_CODING_HPP
#define RFNOC_CODING_HPP

#include "rfnoc_interface.hpp" 

#ifdef __cplusplus
#include <uhd/rfnoc_graph.hpp>
#include <uhd/rfnoc/block_id.hpp>
#include <uhd/stream.hpp>
#include "tutorial/ldpc_nr_block_ctrl.hpp"
#include "tutorial/puncture_nr_block_ctrl.hpp"
#include "tutorial/interleaver_nr_block_ctrl.hpp"
#include "tutorial/scrambler_nr_block_ctrl.hpp"
#include <complex>
#include <vector>
#include <iostream>

uint8_t* rfnoc_nr_out_formatter_u8(const std::vector<std::complex<int16_t>>& in, 
                                   size_t num_of_samples,
                                   bool* status);
uint32_t* rfnoc_nr_out_formatter_u32(const std::vector<std::complex<int16_t>>& in,
                                     size_t num_of_samples);
std::vector<std::complex<int16_t>> u32_to_sc16(uint32_t* input_stream, size_t num_of_samples);
bool sc16_to_u8(const std::vector<std::complex<int16_t>>& in, 
                size_t num_of_samples,
                uint8_t* out);
uint32_t* sc16_to_u32(const std::vector<std::complex<int16_t>>& in, size_t num_of_samples);
uint8_t* u32_to_u8(uint32_t *in);
uint8_t reverse_u8_bits(uint8_t in);

extern "C" {
#endif

uint32_t set_ldpc_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg); 
uint32_t set_punc_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg);
uint32_t set_intlr_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg);
uint32_t set_scramble_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg);
uint32_t set_nr_decoder_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg, int i);
uint32_t get_nr_decoder_flag(rfnoc_state_t* r);
uint32_t rfnoc_ldpc_in_formatter(uint8_t* in);
uint32_t rfnoc_decoding_in_formatter(int8_t* in);
void rfnoc_ldpc_encoder(uint32_t* input_stream,
                        uint8_t* output_stream,
                        rfnoc_state_t* r, 
                        uint16_t num_of_in_samples, 
                        uint16_t num_of_out_samples);

void rfnoc_nr_encoder_LPI(rfnoc_state_t* r,
                          uint32_t* encoder_in,
                          uint8_t* encoder_out,
                          uint16_t num_of_in_samples,
                          uint16_t num_of_out_samples);

void rfnoc_nr_encoder_LPIS(rfnoc_state_t* r,
                           uint32_t* encoder_in,
                           uint32_t* encoder_out,
                           uint16_t num_of_in_samples,
                           uint16_t num_of_out_samples);

bool rfnoc_nr_decoder_LPI(rfnoc_state_t* r,
                          uint32_t* encoder_in,
                          uint8_t* encoder_out,
                          uint16_t num_of_in_samples,
                          uint16_t num_of_out_samples);

bool rfnoc_nr_decoder_LLR(rfnoc_state_t* r,
                          int32_t* decoder_in,
                          uint8_t* decoder_out,
                          uint16_t num_of_in_samples,
                          uint16_t num_of_out_samples);

// bool rfnoc_nr_decoder_LLR(rfnoc_state_t* r,
//                           uint32_t* user_regs,
//                           int32_t* decoder_in,
//                           uint8_t* decoder_out,
//                           uint16_t num_of_regs,
//                           uint16_t num_of_samples,
//                           uint16_t num_of_out_samples);

int rfnoc_nr_decoder_send(rfnoc_state_t* r,
                          uint32_t* user_regs,
                          int32_t* decoder_in,
                          uint16_t num_of_regs,
                          uint16_t num_of_samples);

int rfnoc_nr_decoder_send_test(rfnoc_state_t* r,
                               int32_t* decoder_in,
                               uint16_t num_of_samples);

void rfnoc_nr_decoder_recv(rfnoc_state_t* r,
                           uint8_t* decoder_out,
                           uint16_t num_of_out_samples,
                           bool* decode_success);

void rfnoc_get_decode_status(rfnoc_state_t* r, 
                             bool* decode_success,
                             int C);

#ifdef __cplusplus
}
#endif

#endif // RFNOC_CODING_HPP
