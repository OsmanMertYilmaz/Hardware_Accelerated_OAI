#ifndef RFNOC_INTERFACE_HPP
#define RFNOC_INTERFACE_HPP

#ifdef __cplusplus
#include <uhd/rfnoc_graph.hpp>
#include <uhd/rfnoc/block_id.hpp>
#include <uhd/stream.hpp>
// #include "tutorial/ldpc_nr_block_ctrl.hpp"
// #include "tutorial/puncture_nr_block_ctrl.hpp"
// #include "tutorial/interleaver_nr_block_ctrl.hpp"
// #include "tutorial/scrambler_nr_block_ctrl.hpp"
#include "tutorial/lpis_encode_nr_block_ctrl.hpp" 
#include "tutorial/lpi_decoder_nr_block_ctrl.hpp"
#include <complex>
#include <vector>
#include <iostream>
#include <uhd/rfnoc/defaults.hpp>
#include <uhd/rfnoc/block_id.hpp>
#include <uhd/rfnoc/ddc_block_control.hpp>
#include <uhd/rfnoc/duc_block_control.hpp>
#include <uhd/rfnoc/mb_controller.hpp>
#include <uhd/rfnoc/radio_control.hpp>
#include <uhd/types/sensors.hpp>
#include <uhd/types/tune_request.hpp>
#include <uhd/utils/graph_utils.hpp>
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <stdio.h>
#include <uhd/version.hpp>
#if UHD_VERSION < 3110000
  #include <uhd/utils/thread_priority.hpp>
#else
  #include <uhd/utils/thread.hpp>
#endif
#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/version.hpp>
#include <boost/lexical_cast.hpp>
#include <boost/algorithm/string.hpp>
#include <boost/thread.hpp>
#include <boost/format.hpp>
#include <iostream>
#include <complex>
#include <fstream>
#include <cmath>
#include <time.h>
#include "common/utils/LOG/log.h"
#include "common_lib.h"
#include "assertions.h"
#include "system.h"

#include "common/utils/LOG/vcd_signal_dumper.h"
#include <sys/resource.h>
#include "openair1/PHY/sse_intrin.h"
#include <dlfcn.h>

void preload_library(const std::string& so_path);

extern "C" {
#endif

// #define LPI
// #define LPIS 
#if defined(LPI) || defined(LPIS) 
  #define RFNOC_CODING  
#else
  #define OAI_CODING
#endif

#ifdef __cplusplus
typedef struct {
  uhd::tx_streamer::sptr tx_streamer;
  uhd::rx_streamer::sptr rx_streamer;
  uhd::rfnoc::radio_control::sptr radio_ctrl;
  uhd::rfnoc::ddc_block_control::sptr ddc_ctrl;
  uhd::rfnoc::duc_block_control::sptr duc_ctrl;
  uhd::tx_metadata_t tx_md;
  uhd::rx_metadata_t rx_md;
} rfnoc_radio_chain_t;

typedef struct {
  uhd::tx_streamer::sptr tx_streamer;
  uhd::rx_streamer::sptr rx_streamer;
  uhd::rfnoc::lpis_encode_nr_block_ctrl::sptr lpis_nr_ctrl;
  uhd::tx_metadata_t tx_md;
  uhd::rx_metadata_t rx_md;
  // uhd::rfnoc::ldpc_nr_block_ctrl::sptr ldpc_nr_ctrl;
  // uhd::rfnoc::puncture_nr_block_ctrl::sptr punc_nr_ctrl;
  // uhd::rfnoc::interleaver_nr_block_ctrl::sptr intlr_nr_ctrl;
  // uhd::rfnoc::scrambler_nr_block_ctrl::sptr scramble_nr_ctrl;
} rfnoc_coding_chain_t;

typedef struct {
  uhd::tx_streamer::sptr tx_streamer;
  uhd::rx_streamer::sptr rx_streamer;
  uhd::rfnoc::lpi_decoder_nr_block_ctrl::sptr lpi_decoder_block_ctrl;
  uhd::tx_metadata_t tx_md;
  uhd::rx_metadata_t rx_md;
} rfnoc_decoding_chain_t;

typedef struct {
  uhd::rfnoc::rfnoc_graph::sptr graph;
  rfnoc_radio_chain_t* rx_radio_chain;
  rfnoc_radio_chain_t* tx_radio_chain;
  rfnoc_coding_chain_t* coding_chain;
  rfnoc_decoding_chain_t* decoding_chain;
  std::string args;

  int tx_forward_nsamps;
  double sample_rate;
  char *gpio_bank;
  // --------------------------------
  // Debug and output control
  // --------------------------------
  int num_underflows;
  int num_overflows;
  int num_seq_errors;
  int64_t tx_count;
  int64_t rx_count;
  int wait_for_first_pps;
  int use_gps;
  //int first_tx;
  //int first_rx;
  //! timestamp of RX packet
  openair0_timestamp rx_timestamp;
} rfnoc_state_t;
#else
typedef struct rfnoc_state_t rfnoc_state_t;
#endif

int set_radio_properties(rfnoc_state_t* r, 
                         openair0_device *device,
                         openair0_config_t *openair0_cfg);
rfnoc_state_t* rfnoc_init(openair0_device *device, openair0_config_t *openair0_cf);
rfnoc_state_t* rfnoc_rfsim_init(openair0_device *device, openair0_config_t *openair0_cf);
void disp_rfnoc_active_connection(rfnoc_state_t* r);

#ifdef __cplusplus
}
#endif

#endif // RFNOC_INTERFACE_HPP

