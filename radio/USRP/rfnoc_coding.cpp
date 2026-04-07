#include <uhd/exception.hpp>
#include <uhd/utils/math.hpp>
#include <uhd/utils/safe_main.hpp>
#include <uhd/utils/thread.hpp>
#include <boost/format.hpp>
#include <chrono>
#include <csignal>
#include <complex>
#include <vector>
#include <iostream>
#include <thread>
#include <fstream>
#include <functional>
#include <iomanip>
#include <cstdint>
#include <dlfcn.h>
#include <uhd/rfnoc/block_id.hpp>
#include <uhd/rfnoc/defaults.hpp>
#include <uhd/rfnoc_graph.hpp>
#include <uhd/utils/graph_utils.hpp>
#include "tutorial/ldpc_nr_block_ctrl.hpp"

#include "rfnoc_coding.hpp"

#include <uhd/rfnoc_graph.hpp>
#include "tutorial/ldpc_nr_block_ctrl.hpp"
#include "tutorial/puncture_nr_block_ctrl.hpp"
#include "tutorial/interleaver_nr_block_ctrl.hpp"
#include "tutorial/scrambler_nr_block_ctrl.hpp"

#define SETUP_TIME 0.1
#define RFNOC_PKG_BIT_LEN 32
#define RFNOC_BYTE_SIZE 4
#define BIT_PER_BYTE 8
#define DECODE_STATUS_REG 4 
 

// #define IS_RFNOC_OUT_CORRECT(mode, actual, expected, encoder_in, len)                   \
//     if ((actual) != (expected)) {                                                 \
//         fprintf(stderr,                                                           \
//                 "%s Assertion failed: %s == %s, but got %zu != %d\n",                \
//                 #mode, #actual, #expected, (size_t)(actual), (expected));                \
//         for (size_t j = 0; j < (len); ++j) {                                      \
//           fprintf(stderr, "DIN: %08X\n", (encoder_in)[(j)]);                      \
//         }                                                                         \
//         abort();                                                                  \
//     }



#define IS_RFNOC_OUT_CORRECT(mode, actual, expected)                   \
    if ((actual) != (expected)) {                                                 \
        fprintf(stderr,                                                           \
                "%s Assertion failed: %s == %s, but got %zu != %d\n",             \
                #mode, #actual, #expected, (size_t)(actual), (expected));          \
        abort();                                                                  \
    }

const uint32_t REG_USER_ADDR = 0;

uint8_t* rfnoc_nr_out_formatter_u8(const std::vector<std::complex<int16_t>>& in, 
                                   size_t num_of_samples,
                                   bool* status) 
{
  uint8_t* out = (uint8_t*)malloc(num_of_samples * sizeof(num_of_samples));
  *status = sc16_to_u8(in, num_of_samples, out);
  return out;
}

uint32_t* rfnoc_nr_out_formatter_u32(const std::vector<std::complex<int16_t>>& in,
                                     size_t num_of_samples)
{
    return sc16_to_u32(in, num_of_samples);
}

std::vector<std::complex<int16_t>> u32_to_sc16(uint32_t* in, size_t num_of_samples)
{
   std::vector<std::complex<int16_t>> out;
   for (size_t i = 0; i < num_of_samples; ++i) {
      out.push_back(std::complex<int16_t>(static_cast<int16_t>((in[i] >> 16) & 0xFFFF),
                                          static_cast<int16_t>(in[i] & 0xFFFF)));
   }
   return out;
}

std::vector<std::complex<int16_t>> i32_to_sc16(int32_t* in, size_t num_of_samples)
{
   std::vector<std::complex<int16_t>> out;
   for (size_t i = 0; i < num_of_samples; ++i) {
      out.push_back(std::complex<int16_t>(static_cast<int16_t>((in[i] & 0xFFFF)),
                                          static_cast<int16_t>(((in[i] >> 16) & 0xFFFF))));
   }
   return out;
}

bool sc16_to_u8(const std::vector<std::complex<int16_t>>& in, 
                size_t num_of_samples,
                uint8_t* out)
{
   uint32_t* temp = sc16_to_u32(in, num_of_samples);
   auto status = (temp[num_of_samples-1] & 1U);

   for (size_t i = 0; i < num_of_samples; ++i) {
      //printf("DOUT %08X\n", temp[i]);
      uint8_t* bytes = u32_to_u8(&temp[i]);
      for (int j = 0; j < RFNOC_BYTE_SIZE; ++j) 
        bytes[j] = reverse_u8_bits(bytes[j]);
      std::memcpy(&out[i * RFNOC_BYTE_SIZE], bytes, RFNOC_BYTE_SIZE * sizeof(uint8_t));
      delete[] bytes;
   }
   delete[] temp;
   return status;
}

uint32_t* sc16_to_u32(const std::vector<std::complex<int16_t>>& in, 
                      size_t num_of_samples)
{
    uint32_t* out = new uint32_t[num_of_samples];
  
    for (size_t i = 0; i < num_of_samples; ++i) {
      out[i] = (static_cast<uint32_t>(static_cast<uint16_t>(in[i].real())) << 16)
               | static_cast<uint32_t>(static_cast<uint16_t>(in[i].imag()));
    }
    return out;
}

uint8_t* u32_to_u8(uint32_t *in)
{
    uint8_t* out = new uint8_t[RFNOC_BYTE_SIZE];
    for (int i = 0; i < RFNOC_BYTE_SIZE; ++i) {
      out[i] =  (*in >> (8 * i)) & 0xFF; 
    }
    return out;
}

uint8_t reverse_nibbles[16] = {
    0x0, 0x8, 0x4, 0xC,
    0x2, 0xA, 0x6, 0xE,
    0x1, 0x9, 0x5, 0xD,
    0x3, 0xB, 0x7, 0xF
};

uint8_t reverse_u8_bits(uint8_t in) {
    return (reverse_nibbles[in & 0x0F] << 4) | reverse_nibbles[(in & 0xF0) >> 4];
}

extern "C" {

// uint32_t set_ldpc_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg) {
//    r->coding_chain->ldpc_nr_ctrl->regs().poke32(0, poke_user_reg, uhd::time_spec_t::ASAP, true);
// // return r->coding_chain->ldpc_nr_ctrl->regs().peek32(REG_USER_ADDR);
//    return 0;
// }

// uint32_t set_punc_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg) {
//    r->coding_chain->punc_nr_ctrl->regs().poke32(0, poke_user_reg, uhd::time_spec_t::ASAP, true);
// // return r->coding_chain->punc_nr_ctrl->regs().peek32(REG_USER_ADDR);
//    return 0;
// }

// uint32_t set_intlr_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg) {
//    r->coding_chain->intlr_nr_ctrl->regs().poke32(0, poke_user_reg, uhd::time_spec_t::ASAP, true);
// // return r->coding_chain->intlr_nr_ctrl->regs().peek32(REG_USER_ADDR);
//    return 0;
// }

// uint32_t set_scramble_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg) {
//    r->coding_chain->scramble_nr_ctrl->regs().poke32(0, poke_user_reg, uhd::time_spec_t::ASAP, true);
// // return = r->coding_chain->scramble_nr_ctrl->regs().peek32(REG_USER_ADDR);   
//    return 0; 
// }

uint32_t set_nr_decoder_user_reg(rfnoc_state_t* r, uint32_t poke_user_reg, int i) {
   r->decoding_chain->lpi_decoder_block_ctrl->regs().poke32(0, poke_user_reg, uhd::time_spec_t::ASAP, true);
   //  printf("%08X, %d\n", r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(REG_USER_ADDR+i), REG_USER_ADDR+i);
   return 0; 
}

uint32_t get_nr_decoder_flag(rfnoc_state_t* r) {
  return (r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(0) >> 31) & 1U; 
}

uint32_t rfnoc_ldpc_in_formatter(uint8_t* in) {
    uint32_t out = 0;
    for (int i = 0; i < RFNOC_BYTE_SIZE; i++)
      out |= ((uint32_t)reverse_u8_bits(*(in + i)) << (i * 8)); 
    return out; 
}

uint32_t rfnoc_decoding_in_formatter(int8_t* in) {
    uint32_t out = 0;
    for (int i = 0; i < RFNOC_BYTE_SIZE; i++) {
      in[i] = (in[i] < 0) ? (-15) : 15; 
      // in[i] = (in[i] < -31) ? (-31) : in[i];
      // in[i] = (in[i] > 31) ? (31) : in[i];
      out |= ((uint32_t)(uint8_t)(in[i]*-1)) << (8u * i);;
    } 
    return out; 
}

void rfnoc_nr_encoder_LPIS(rfnoc_state_t* r,
                           uint32_t* encoder_in,
                           uint32_t* encoder_out,
                           uint16_t num_of_in_samples,
                           uint16_t num_of_out_samples)
{
  auto in = u32_to_sc16(encoder_in, num_of_in_samples);

  size_t num_tx = r->coding_chain->tx_streamer->send(&in.front(), in.size(), r->coding_chain->tx_md); (void) num_tx;
  // std::cout << "Number of Transmitted Samples: " << std::dec << num_tx << std::endl;
  std::vector<std::complex<int16_t>> output_stream(num_of_out_samples, std::complex<int16_t>(0, 0));
  size_t num_rx = r->coding_chain->rx_streamer->recv(&output_stream.front(), output_stream.size(), r->coding_chain->rx_md);
  // std::cout << "Number of Received Samples: " << std::dec << num_rx << std::endl;
  // std::cout << "rx metada: " << r->coding_chain->rx_md.strerror() << std::endl ;
  IS_RFNOC_OUT_CORRECT("Coding", num_rx, num_of_out_samples);
  auto tmp_ptr = rfnoc_nr_out_formatter_u32(output_stream, num_rx);

  std::copy(tmp_ptr,
            tmp_ptr + num_of_out_samples,
            encoder_out);

  delete[] tmp_ptr;
}

void rfnoc_nr_encoder_LPI(rfnoc_state_t* r,
                          uint32_t* encoder_in,
                          uint8_t* encoder_out,
                          uint16_t num_of_in_samples,
                          uint16_t num_of_out_samples)
{
  auto in = u32_to_sc16(encoder_in, num_of_in_samples);

  size_t num_tx = r->coding_chain->tx_streamer->send(&in.front(), in.size(), r->coding_chain->tx_md); (void) num_tx;
  // std::cout << "Number of Transmitted Samples: " << std::dec << num_tx << std::endl;
  std::vector<std::complex<int16_t>> output_stream(num_of_out_samples, std::complex<int16_t>(0, 0));
  size_t num_rx = r->coding_chain->rx_streamer->recv(&output_stream.front(), output_stream.size(), r->coding_chain->rx_md);
  // std::cout << "Number of Received Samples: " << std::dec << num_rx << std::endl;
  // std::cout << "rx metada: " << r->coding_chain->rx_md.strerror() << std::endl ;
  IS_RFNOC_OUT_CORRECT("Coding", num_rx, num_of_out_samples);
  bool* status = NULL;
  auto tmp_ptr = rfnoc_nr_out_formatter_u8(output_stream, num_rx, status);

  std::copy(tmp_ptr,
            tmp_ptr + num_of_out_samples * RFNOC_PKG_BIT_LEN,
            encoder_out);

  delete[] tmp_ptr;
}

int rfnoc_nr_decoder_send(rfnoc_state_t* r,
                          uint32_t* user_regs,
                          int32_t* decoder_in,
                          uint16_t num_of_regs,
                          uint16_t num_of_samples)
{
  std::vector<std::complex<int16_t>> in_regs = u32_to_sc16(user_regs, num_of_regs);
  std::vector<std::complex<int16_t>> in_sample = i32_to_sc16(decoder_in, num_of_samples);
  std::vector<std::complex<int16_t>> in;
  in.reserve(in_regs.size() + in_sample.size());
  in.insert(in.end(), in_regs.begin(), in_regs.end());
  in.insert(in.end(), in_sample.begin(), in_sample.end());

  const size_t max_chunk = 2000; 
  size_t num_tx = 0 ;
  size_t total_samples = in.size() ;

  while (num_tx < total_samples) {
    size_t remaining_samp = total_samples - num_tx;
    size_t to_send = std::min(max_chunk, remaining_samp); 
    const std::complex<int16_t>* buf_ptr = &in[num_tx];
    size_t sent_amount = r->decoding_chain->tx_streamer->send(buf_ptr, to_send, r->decoding_chain->tx_md);
    num_tx += sent_amount; 
  }

  return num_tx;
}

int rfnoc_nr_decoder_send_test(rfnoc_state_t* r,
                               int32_t* decoder_in,
                               uint16_t num_of_samples)
{
  std::vector<std::complex<int16_t>> in = i32_to_sc16(decoder_in, num_of_samples);
  // for (size_t i = 0; i < in.size(); i++)
  //   std::cout << "DIN: " << in[i] << std::endl;
  const size_t max_chunk = 2000; 
  size_t num_tx = 0 ;
  size_t total_samples = in.size() ;

  while (num_tx < total_samples) {
    size_t remaining_samp = total_samples - num_tx;
    size_t to_send = std::min(max_chunk, remaining_samp); 
    const std::complex<int16_t>* buf_ptr = &in[num_tx];
    size_t sent_amount = r->decoding_chain->tx_streamer->send(buf_ptr, to_send, r->decoding_chain->tx_md);
    num_tx += sent_amount; 
  }

  return num_tx;
}

void rfnoc_nr_decoder_recv(rfnoc_state_t* r,
                           uint8_t* decoder_out,
                           uint16_t num_of_out_samples,
                           bool* decode_success)
{
  std::vector<std::complex<int16_t>> output_stream(num_of_out_samples, std::complex<int16_t>(0, 0));
  // std::cout << std::setfill('0') << std::setw(8) << std::hex << (r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(8)) << std::endl;
  size_t num_rx = r->decoding_chain->rx_streamer->recv(&output_stream.front(), output_stream.size(), r->decoding_chain->rx_md);
  std::cout << "rx metada: " << r->decoding_chain->rx_md.strerror() << std::endl ;

  // auto user_reg_read3 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(8);
  // std::cout << "DEBUG3, ADDR:8 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read3 << std::endl;
  // auto user_reg_read4 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(12);
  // std::cout << "DEBUG4, ADDR:12 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read4 << std::endl;
  // auto user_reg_read5 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(16);
  // std::cout << "DEBUG4, ADDR:16 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read5 << std::endl;
  // auto user_reg_read6 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(20);
  // std::cout << "DEBUG4, ADDR:20 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read6 << std::endl;
  // auto user_reg_read7 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(24);
  // std::cout << "DEBUG4, ADDR:24 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read7 << std::endl;
  // auto user_reg_read8 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(28);
  // std::cout << "DEBUG4, ADDR:28 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read8 << std::endl;
  // auto user_reg_read9 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(32);
  // std::cout << "DEBUG4, ADDR:32 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read9 << std::endl;
  // auto user_reg_read10 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(36);
  // std::cout << "DEBUG4, ADDR:36 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read10 << std::endl;
  // auto user_reg_read11 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(40);
  // std::cout << "DEBUG4, ADDR:40 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read11 << std::endl;
  // auto user_reg_read12 = r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(44);
  // std::cout << "DEBUG4, ADDR:44 "
  //           << std::uppercase << std::hex << std::setw(8) << std::setfill('0')
  //           << user_reg_read12 << std::dec << std::endl;
  // printf("\n");
  
  IS_RFNOC_OUT_CORRECT("Decoding", num_rx, num_of_out_samples);
  if (r->decoding_chain->rx_md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
    AssertFatal(1!=0, "Bye...");
  } 
  auto tmp_ptr = rfnoc_nr_out_formatter_u8(output_stream, num_rx, decode_success);
  std::copy(tmp_ptr,
            tmp_ptr + (num_of_out_samples*RFNOC_BYTE_SIZE),
            decoder_out);
  delete[] tmp_ptr;

  return ;
}


void rfnoc_get_decode_status(rfnoc_state_t* r, bool* decode_status, int C)
{
  uint32_t decode_status_reg = (r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(DECODE_STATUS_REG));

  for (int i = 0; i < C; i++) {
    decode_status[i] = (decode_status_reg >> (C - 1 - i)) & 1U;
  }  
}

bool rfnoc_nr_decoder_LLR(rfnoc_state_t* r,
                          int32_t* decoder_in,
                          uint8_t* decoder_out,
                          uint16_t num_of_in_samples,
                          uint16_t num_of_out_samples)
{
  auto in = i32_to_sc16(decoder_in, num_of_in_samples);
  const size_t max_chunk = 2000; 
  size_t num_tx = 0 ;
  size_t total_samples = in.size() ;

  while (num_tx < total_samples) {
    size_t remaining_samp = total_samples - num_tx ;
    size_t to_send = std::min(max_chunk, remaining_samp) ; 
    const std::complex<int16_t>* buf_ptr = &in[num_tx];
    size_t sent_amount = r->decoding_chain->tx_streamer->send(buf_ptr, to_send, r->decoding_chain->tx_md);
    num_tx += sent_amount; 
  }
  (void) num_tx;

  std::vector<std::complex<int16_t>> output_stream(num_of_out_samples, std::complex<int16_t>(0, 0));
  size_t num_rx = r->decoding_chain->rx_streamer->recv(&output_stream.front(), output_stream.size(), r->decoding_chain->rx_md);
  bool decode_success = (r->decoding_chain->lpi_decoder_block_ctrl->regs().peek32(0)) & 0x200;
  bool* status = NULL;
  auto tmp_ptr = rfnoc_nr_out_formatter_u8(output_stream, num_rx, status);
  IS_RFNOC_OUT_CORRECT("Decoding", num_rx, num_of_out_samples);
  std::copy(tmp_ptr,
            tmp_ptr + (num_of_out_samples*RFNOC_BYTE_SIZE),
            decoder_out);

  delete[] tmp_ptr;

  return decode_success;
}

}
