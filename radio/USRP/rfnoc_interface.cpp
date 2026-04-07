#include "rfnoc_interface.hpp"

#define _LARGEFILE_SOURCE
#define _FILE_OFFSET_BITS 64
#define SETUP_TIME 0.1

/** @addtogroup _USRP_PHY_RF_INTERFACE_
 * @{
 */
extern int usrp_tx_thread;

/*! \brief USRPB210 RX calibration table */
rx_gain_calib_table_t calib_table_rfnoc_b210[] = {
  {3500000000.0,44.0},
  {2660000000.0,49.0},
  {2300000000.0,50.0},
  {1880000000.0,53.0},
  {816000000.0,58.0},
  {-1,0}
};

/*! \brief USRPB210 RX calibration table */
rx_gain_calib_table_t calib_table_rfnoc_b210_38[] = {
  {3500000000.0,44.0},
  {2660000000.0,49.8},
  {2300000000.0,51.0},
  {1880000000.0,53.0},
  {816000000.0,57.0},
  {-1,0}
};

/*! \brief USRPx310 RX calibration table */
rx_gain_calib_table_t calib_table_rfnoc_x310[] = {
  {3500000000.0,77.0},
  {2660000000.0,81.0},
  {2300000000.0,81.0},
  {1880000000.0,82.0},
  {816000000.0,85.0},
  {-1,0}
};

/*! \brief USRPn3xf RX calibration table */
rx_gain_calib_table_t calib_table_rfnoc_n310[] = {
  {3500000000.0,0.0},
  {2660000000.0,0.0},
  {2300000000.0,0.0},
  {1880000000.0,0.0},
  {816000000.0, 0.0},
  {-1,0}
};

/*! \brief Empty RX calibration table */
rx_gain_calib_table_t calib_table_rfnoc_none[] = {
  {3500000000.0,0.0},
  {2660000000.0,0.0},
  {2300000000.0,0.0},
  {1880000000.0,0.0},
  {816000000.0, 0.0},
  {-1,0}
};

void preload_library(const std::string& so_path)
{
    void* handle = dlopen(so_path.c_str(), RTLD_NOW | RTLD_GLOBAL);
    if (!handle) {
        std::cerr << "[!] Failed to preload " << so_path << ": " << dlerror() << std::endl;
        std::exit(EXIT_FAILURE);
    }
    else {
        std::cout << "[*] Successfully preloaded: " << so_path << std::endl;
    }
}

int check_ref_locked_rfnoc(rfnoc_state_t *r, size_t mboard) {
  std::vector<std::string> sensor_names =  r->graph->get_mb_controller(mboard)->get_sensor_names();
  bool ref_locked = false;

  if(std::find(sensor_names.begin(), sensor_names.end(), "ref_locked") != sensor_names.end()) {
    std::cout << "Waiting for reference lock..." << std::flush;

    for (int i = 0; i < 30 and not ref_locked; i++) {
      ref_locked = r->graph->get_mb_controller(mboard)->get_sensor("ref_locked").to_bool();

      if (not ref_locked) {
        std::cout << "." << std::flush;
        boost::this_thread::sleep(boost::posix_time::seconds(1));
      }
    }

    if(ref_locked) {
      std::cout << "LOCKED" << std::endl;
    } else {
      std::cout << "FAILED" << std::endl;
    }
  } else {
    std::cout << boost::format("ref_locked sensor not present on this board.\n");
  }

  return ref_locked;
}

int sync_to_gps_rfnoc(openair0_device *device, rfnoc_state_t *r) {
  try {
    size_t num_mboards = r->graph->get_num_mboards();
    size_t num_gps_locked = 0;

    for (size_t mboard = 0; mboard < num_mboards; mboard++) {
      std::cout << "Synchronizing mboard " << mboard << ": " << r->graph->get_mb_controller(mboard)->get_mboard_name() << std::endl;
      bool ref_locked = check_ref_locked_rfnoc(r, mboard);

      if (ref_locked) {
        std::cout << boost::format("Ref Locked\n");
      } else {
        std::cout << "Failed to lock to GPSDO 10 MHz Reference. Exiting." << std::endl;
        exit(EXIT_FAILURE);
      }

      //Wait for GPS lock
      bool gps_locked = r->graph->get_mb_controller(mboard)->get_sensor("gps_locked").to_bool();

      if(gps_locked) {
        num_gps_locked++;
        std::cout << boost::format("GPS Locked\n");
      } else {
        LOG_W(HW,"WARNING:  GPS not locked - time will not be accurate until locked\n");
      }

      //Set to GPS time
      uhd::time_spec_t gps_time = uhd::time_spec_t(time_t(r->graph->get_mb_controller(mboard)->get_sensor("gps_time").to_int()));  
      r->graph->get_mb_controller(mboard)->get_timekeeper(0)->set_time_next_pps(gps_time+1.0);
      
      //Wait for it to apply
      //The wait is 2 seconds because N-Series has a known issue where
      //the time at the last PPS does not properly update at the PPS edge
      //when the time is actually set.
      boost::this_thread::sleep(boost::posix_time::seconds(2));
      //Check times
      gps_time = uhd::time_spec_t(time_t(r->graph->get_mb_controller(mboard)->get_sensor("gps_time").to_int()));
      uhd::time_spec_t time_last_pps = r->graph->get_mb_controller(mboard)->get_timekeeper(0)->get_time_last_pps();
      std::cout << "USRP time: " << (boost::format("%0.9f") % time_last_pps.get_real_secs()) << std::endl;
      std::cout << "GPSDO time: " << (boost::format("%0.9f") % gps_time.get_real_secs()) << std::endl;
      if (gps_time.get_real_secs() == time_last_pps.get_real_secs())
          std::cout << std::endl << "SUCCESS: USRP time synchronized to GPS time" << std::endl << std::endl;
      else
          std::cerr << std::endl << "ERROR: Failed to synchronize USRP time to GPS time" << std::endl << std::endl;
    }

    if (num_gps_locked == num_mboards and num_mboards > 1) {
      //Check to see if all USRP times are aligned
      //First, wait for PPS.
      uhd::time_spec_t time_last_pps = r->graph->get_mb_controller(0)->get_timekeeper(0)->get_time_last_pps();

      while (time_last_pps == r->graph->get_mb_controller(0)->get_timekeeper(0)->get_time_last_pps()) {
        boost::this_thread::sleep(boost::posix_time::milliseconds(1));
      }

      //Sleep a little to make sure all devices have seen a PPS edge
      boost::this_thread::sleep(boost::posix_time::milliseconds(200));
      //Compare times across all mboards
      bool all_matched = true;
      uhd::time_spec_t mboard0_time =r->graph->get_mb_controller(0)->get_timekeeper(0)->get_time_last_pps();

      for (size_t mboard = 1; mboard < num_mboards; mboard++) {
        uhd::time_spec_t mboard_time = r->graph->get_mb_controller(mboard)->get_timekeeper(0)->get_time_last_pps();

        if (mboard_time != mboard0_time) {
          all_matched = false;
          std::cerr << (boost::format("ERROR: Times are not aligned: USRP 0=%0.9f, USRP %d=%0.9f")
                        % mboard0_time.get_real_secs()
                        % mboard
                        % mboard_time.get_real_secs()) << std::endl;
        }
      }

      if (all_matched) {
        std::cout << "SUCCESS: USRP times aligned" << std::endl << std::endl;
      } else {
        std::cout << "ERROR: USRP times are not aligned" << std::endl << std::endl;
      }
    }
  } catch (std::exception &e) {
    std::cout << boost::format("\nError: %s") % e.what();
    std::cout << boost::format("This could mean that you have not installed the GPSDO correctly.\n\n");
    std::cout << boost::format("Visit one of these pages if the problem persists:\n");
    std::cout << boost::format(" * N2X0/E1X0: http://files.ettus.com/manual/page_gpsdo.html");
    std::cout << boost::format(" * X3X0: http://files.ettus.com/manual/page_gpsdo_x3x0.html\n\n");
    std::cout << boost::format(" * E3X0: http://files.ettus.com/manual/page_usrp_e3x0.html#e3x0_hw_gps\n\n");
    exit(EXIT_FAILURE);
  }

  return EXIT_SUCCESS;
}

/*! \brief Set RX gain offset
 * \param openair0_cfg RF frontend parameters set by application
 * \param chain_index RF chain to apply settings to
 * \returns 0 in success
 */
void set_rx_gain_offset_rfnoc(openair0_config_t *openair0_cfg, int chain_index,int bw_gain_adjust) {
  int i=0;
  // loop through calibration table to find best adjustment factor for RX frequency
  double min_diff = 6e9,diff,gain_adj=0.0;

  if (bw_gain_adjust==1) {
    switch ((int)openair0_cfg[0].sample_rate) {
      case 46080000:
        break;

      case 30720000:
        break;

      case 23040000:
        gain_adj=1.25;
        break;

      case 15360000:
        gain_adj=3.0;
        break;

      case 7680000:
        gain_adj=6.0;
        break;

      case 3840000:
        gain_adj=9.0;
        break;

      case 1920000:
        gain_adj=12.0;
        break;

      default:
        LOG_E(HW,"unknown sampling rate %d\n",(int)openair0_cfg[0].sample_rate);
        //exit(-1);
        break;
    }
  }

  while (openair0_cfg->rx_gain_calib_table[i].freq>0) {
    diff = fabs(openair0_cfg->rx_freq[chain_index] - openair0_cfg->rx_gain_calib_table[i].freq);
    LOG_I(HW,"cal %d: freq %f, offset %f, diff %f\n",
          i,
          openair0_cfg->rx_gain_calib_table[i].freq,
          openair0_cfg->rx_gain_calib_table[i].offset,diff);

    if (min_diff > diff) {
      min_diff = diff;
      openair0_cfg->rx_gain_offset[chain_index] = openair0_cfg->rx_gain_calib_table[i].offset+gain_adj;
    }

    i++;
  }
}

static bool rfnoc_is_equal(double a, double b) {
  return std::fabs(a-b) < std::numeric_limits<double>::epsilon();
}


#define ATR_MASK 0x7f 
#define ATR_RX   0x50 
#define ATR_XX   0x20 
#define MAN_MASK ATR_MASK ^ 0xFFF 

static void rfnoc_trx_usrp_start_interdigital_gpio(openair0_device *device, rfnoc_state_t *r)
{
  AssertFatal(device->type == USRP_X400_DEV,
              "interdigital frontend device for beam management can only be used together with an X400\n");
  // set data direction register (DDR) to output
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "DDR", 0xfff);
  // set lower GPIO#1 to be controlled automatically by ATR (the rest  bits are controlled manually)
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "CTRL", (1 << 1));
  // set GPIO1 (Tx/Rx1)  to 1 for MHU1 for transmistting
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "ATR_XX", (1 << 1));
  // set GPIO4 (ID0) to 1 and GPIO2 (TX/RX2) &GPIO3 (ID1) to 0
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "OUT", (1 << 4));
}

static void rfnoc_trx_usrp_start_generic_gpio(openair0_device *device, rfnoc_state_t *r)
{
  // setup GPIO for TDD, GPIO(4) = ATR_RX
  // set data direction register (DDR) to output
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "DDR", 0xfff);
  // set bits to be controlled automatically by ATR
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "CTRL", ATR_MASK);
  // set bits to 1 when the radio is only receiving (ATR_RX)
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "ATR_RX", ATR_RX);
  // set bits to 1 when the radio is transmitting and receiveing (ATR_XX)
  // (we use full duplex here, because our RX is on all the time - this might need to change later)
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "ATR_XX", ATR_XX);
  // set all other pins to manual
  r->rx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "OUT", MAN_MASK);
}

static int rfnoc_trx_usrp_start(openair0_device *device) 
{
  rfnoc_state_t* r = (rfnoc_state_t *)device->priv;

  r->gpio_bank = (char *) "FP0"; 

#if UHD_VERSION>4000000
  if (device->type == USRP_X400_DEV) {
    // Set every pin on GPIO0 to be controlled by DB0_RF0
    std::vector<std::string> sxx{12, "DB0_RF0"};
    r->gpio_bank = (char *) "GPIO0";
    for (size_t i = 0; i < r->graph->get_num_mboards(); i++) { 
      r->graph->get_mb_controller(i)->set_gpio_src(r->gpio_bank, sxx);
    } 
  }
#endif


  switch (device->openair0_cfg->gpio_controller) {
    case RU_GPIO_CONTROL_NONE:
      break;
    case RU_GPIO_CONTROL_GENERIC:
      rfnoc_trx_usrp_start_generic_gpio(device, r);
      break;
    case RU_GPIO_CONTROL_INTERDIGITAL:
      rfnoc_trx_usrp_start_interdigital_gpio(device, r);
      break;
    default:
      AssertFatal(false, "illegal GPIO controller %d\n", device->openair0_cfg->gpio_controller);
  }

  r->wait_for_first_pps = 1;
  r->rx_count = 0;
  r->tx_count = 0;
  //s->first_tx = 1;
  //s->first_rx = 1;
  r->rx_timestamp = 0;

    //wait for next pps
  uhd::time_spec_t last_pps = r->graph->get_mb_controller(0)->get_timekeeper(0)->get_time_last_pps();
  uhd::time_spec_t current_pps = r->graph->get_mb_controller(0)->get_timekeeper(0)->get_time_last_pps();
  while(current_pps == last_pps) {
    boost::this_thread::sleep(boost::posix_time::milliseconds(1));
    current_pps = r->graph->get_mb_controller(0)->get_timekeeper(0)->get_time_last_pps();
  }

  LOG_I(HW,"current pps at %f, starting streaming at %f\n",current_pps.get_real_secs(),current_pps.get_real_secs()+1.0);

  uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
  cmd.time_spec = uhd::time_spec_t(current_pps+1.0);
  cmd.stream_now = false; // start at constant delay
  r->rx_radio_chain->rx_streamer->issue_stream_cmd(cmd);

  return 0;
}

static void rfnoc_trx_usrp_send_end_of_burst(rfnoc_state_t* r)
{
  // if last packet sent was end of burst no need to do anything. otherwise send end of burst packet
  if (r->tx_radio_chain->tx_md.end_of_burst)
    return;
  r->tx_radio_chain->tx_md.end_of_burst = true;
  r->tx_radio_chain->tx_md.start_of_burst = false;
  r->tx_radio_chain->tx_md.has_time_spec = false;
  r->tx_radio_chain->tx_streamer->send("", 0, r->tx_radio_chain->tx_md);
}

static void rfnoc_trx_usrp_finish_rx(rfnoc_state_t* r)
{
  /* finish rx by sending STREAM_MODE_STOP_CONTINUOUS */
  uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
  r->rx_radio_chain->rx_streamer->issue_stream_cmd(cmd);

  /* collect all remaining samples (not sure if needed) */
  size_t samples;
  uint8_t buf[1024];
  std::vector<void *> buff_ptrs;
  int num_of_rx_channels = 4; // s->usrp->get_rx_num_channels() 
  for (int i = 0; i < num_of_rx_channels; i++) buff_ptrs.push_back(buf); 
  do {
    samples = r->rx_radio_chain->rx_streamer->recv(buff_ptrs, 
                                                   sizeof(buf)/4, 
                                                   r->rx_radio_chain->rx_md);
  } while (samples > 0);
}

static void rfnoc_trx_usrp_write_reset(openair0_thread_t *wt);

/*! \brief Terminate operation of the USRP transceiver -- free all associated resources
 * \param device the hardware to use
 */
static void rfnoc_trx_usrp_end(openair0_device *device) {
  if (device == NULL)
    return;

  rfnoc_state_t *r = (rfnoc_state_t *)device->priv;

  AssertFatal(r != NULL, "%s() called on uninitialized USRP\n", __func__);
  iqrecorder_end(device);

  LOG_I(HW, "releasing USRP\n");
  if (usrp_tx_thread != 0)
    rfnoc_trx_usrp_write_reset(&device->write_thread);

  /* finish tx and rx */
  rfnoc_trx_usrp_send_end_of_burst(r);
  rfnoc_trx_usrp_finish_rx(r);
  /* set tx_stream, rx_stream, and usrp to NULL to clear/free them */
  r->tx_radio_chain->tx_streamer = NULL;
  r->rx_radio_chain->rx_streamer = NULL;
  r->graph = NULL;
  free(r);
  device->priv = NULL;
  device->trx_start_func = NULL;
  device->trx_get_stats_func = NULL;
  device->trx_reset_stats_func = NULL;
  device->trx_end_func = NULL;
  device->trx_stop_func = NULL;
  device->trx_set_freq_func = NULL;
  device->trx_set_gains_func = NULL;
  device->trx_write_init = NULL;
}

/*! \brief Called to send samples to the USRP RF target
      @param device pointer to the device structure specific to the RF hardware target
      @param timestamp The timestamp at which the first sample MUST be sent
      @param buff Buffer which holds the samples
      @param nsamps number of samples to be sent
      @param antenna_id index of the antenna if the device has multiple antennas
      @param flags flags must be set to true if timestamp parameter needs to be applied
*/
static int rfnoc_trx_usrp_write(openair0_device *device,
                                openair0_timestamp timestamp,
                                void **buff,
                                int nsamps,
                                int cc,
                                int flags) {
  int ret=0;
  rfnoc_state_t *r = (rfnoc_state_t *)device->priv;
  // printf("rfnoc_trx_usrp_write Timestamp: %lu\n", timestamp);
  timestamp -= device->openair0_cfg->command_line_sample_advance + device->openair0_cfg->tx_sample_advance;
  int nsamps2;  // aligned to upper 32 or 16 byte boundary

  radio_tx_burst_flag_t flags_burst = (radio_tx_burst_flag_t) (flags & 0xf);
  radio_tx_gpio_flag_t flags_gpio = (radio_tx_gpio_flag_t) ((flags >> 4) & 0x1fff);

  int end;
  openair0_thread_t *write_thread = &device->write_thread;
  openair0_write_package_t *write_package = write_thread->write_package;

  AssertFatal( MAX_WRITE_THREAD_BUFFER_SIZE >= cc,"Do not support more than %d cc number\n", MAX_WRITE_THREAD_BUFFER_SIZE);

  bool first_packet_state=false,last_packet_state=false;

    if (flags_burst == TX_BURST_START) {
      //      r->tx_radio_chain->tx_md.start_of_burst = true;
      //      r->tx_radio_chain->tx_md.end_of_burst = false;
      first_packet_state = true;
      last_packet_state  = false;
    } else if (flags_burst == TX_BURST_END) {
      //r->tx_radio_chain->tx_md.start_of_burst = false;
      //r->tx_radio_chain->tx_md.end_of_burst = true;
      first_packet_state = false;
      last_packet_state  = true;
    } else if (flags_burst == TX_BURST_START_AND_END) {
    //  r->tx_radio_chain->tx_md.start_of_burst = true;
    //  r->tx_radio_chain->tx_md.end_of_burst = true;
      first_packet_state = true;
      last_packet_state  = true;
    } else if (flags_burst == TX_BURST_MIDDLE) {
    //  r->tx_radio_chain->tx_md.start_of_burst = false;
    //  r->tx_radio_chain->tx_md.end_of_burst = false;
      first_packet_state = false;
      last_packet_state  = false;
    }
    else if (flags_burst==10) { // fail safe mode
     // r->tx_radio_chain->tx_md.has_time_spec = false;
     // r->tx_radio_chain->tx_md.start_of_burst = false;
     // r->tx_radio_chain->tx_md.end_of_burst = true;
     first_packet_state = false;
     last_packet_state  = true;
    }

    if (usrp_tx_thread == 0) {
      nsamps2 = (nsamps+7)>>3;
      simde__m256i buff_tx[cc < 2 ? 2 : cc][nsamps2];

      // bring RX data into 12 LSBs for softmodem RX
      for (int i = 0; i < cc; i++) {
        for (int j = 0; j < nsamps2; j++) {
          if ((((uintptr_t)buff[i]) & 0x1F) == 0) {
            buff_tx[i][j] = simde_mm256_slli_epi16(((simde__m256i *)buff[i])[j], 4);
          } else {
            simde__m256i tmp = simde_mm256_loadu_si256(((simde__m256i *)buff[i]) + j);
            buff_tx[i][j] = simde_mm256_slli_epi16(tmp, 4);
          }
        }
    }

    r->tx_radio_chain->tx_md.has_time_spec  = true;
    r->tx_radio_chain->tx_md.start_of_burst = (r->tx_count==0) ? true : first_packet_state;
    r->tx_radio_chain->tx_md.end_of_burst   = last_packet_state;
    r->tx_radio_chain->tx_md.time_spec      = uhd::time_spec_t::from_ticks(timestamp, r->sample_rate);
    r->tx_count++;

VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_BEAM_SWITCHING_GPIO,1);
    // bit 13 enables gpio 
    if ((flags_gpio & TX_GPIO_CHANGE) != 0) {
      // push GPIO bits 
// ######################## set_command_time ??? ########################
      r->tx_radio_chain->radio_ctrl->set_command_time(r->tx_radio_chain->tx_md.time_spec, 0);
      r->tx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "OUT", flags_gpio);
      r->tx_radio_chain->radio_ctrl->clear_command_time(0);
    }
VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME(VCD_SIGNAL_DUMPER_FUNCTIONS_BEAM_SWITCHING_GPIO,0);

    if (cc>1) {
      std::vector<void *> buff_ptrs;

      for (int i=0; i<cc; i++)
        buff_ptrs.push_back(&(((int16_t *)buff_tx[i])[0]));

      ret = (int)r->tx_radio_chain->tx_streamer->send(buff_ptrs, nsamps, r->tx_radio_chain->tx_md);
    }
    else {
      ret = (int)r->tx_radio_chain->tx_streamer->send(&(((int16_t *)buff_tx[0])[0]), nsamps, r->tx_radio_chain->tx_md);
    }

    if (ret != nsamps) LOG_E(HW,"[xmit] tx samples %d != %d\n",ret,nsamps);
    return ret;
    } else {
      pthread_mutex_lock(&write_thread->mutex_write);

      if (write_thread->count_write >= MAX_WRITE_THREAD_PACKAGE) {
        LOG_W(HW,
              "Buffer overflow, count_write = %d, start = %d end = %d, resetting write package\n",
              write_thread->count_write,
              write_thread->start,
              write_thread->end);
        write_thread->end = write_thread->start;
        write_thread->count_write = 0;
      }

      end = write_thread->end;
      write_package[end].timestamp = timestamp;
      write_package[end].nsamps = nsamps;
      write_package[end].cc = cc;
      write_package[end].first_packet = first_packet_state;
      write_package[end].last_packet = last_packet_state;
      write_package[end].flags_gpio = flags_gpio;
      for (int i = 0; i < cc; i++)
        write_package[end].buff[i] = buff[i];
      write_thread->count_write++;
      write_thread->end = (write_thread->end + 1) % MAX_WRITE_THREAD_PACKAGE;
      LOG_D(HW, "Signaling TX TS %llu\n", (unsigned long long)timestamp);
      pthread_cond_signal(&write_thread->cond_write);
      pthread_mutex_unlock(&write_thread->mutex_write);
      return 0;
    }
}

//-----------------------start--------------------------
/*! \brief Called to send samples to the USRP RF target
      @param device pointer to the device structure specific to the RF hardware target
      @param timestamp The timestamp at which the first sample MUST be sent
      @param buff Buffer which holds the samples
      @param nsamps number of samples to be sent
      @param antenna_id index of the antenna if the device has multiple antennas
      @param flags flags must be set to true if timestamp parameter needs to be applied
*/
void *rfnoc_trx_usrp_write_thread(void * arg){
  int ret=0;
  openair0_device *device=(openair0_device *)arg;
  openair0_thread_t *write_thread = &device->write_thread;
  openair0_write_package_t *write_package = write_thread->write_package;

  rfnoc_state_t *r;
  int nsamps2;  // aligned to upper 32 or 16 byte boundary
  int start;
  openair0_timestamp timestamp;
  void               **buff;
  int                nsamps;
  int                cc;
  signed char        first_packet;
  signed char        last_packet;
  int                flags_gpio;

  printf("rfnoc_trx_usrp_write_thread started on cpu %d\n",sched_getcpu());
  while(1){
    pthread_mutex_lock(&write_thread->mutex_write);
    while (write_thread->count_write == 0) {
      pthread_cond_wait(&write_thread->cond_write,&write_thread->mutex_write); // this unlocks mutex_rxtx while waiting and then locks it again
    }
    if (write_thread->write_thread_exit)
      break;
    VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME( VCD_SIGNAL_DUMPER_FUNCTIONS_TRX_WRITE_THREAD, 1 );
    r = (rfnoc_state_t *)device->priv;
    start = write_thread->start;
    timestamp    = write_package[start].timestamp;
    buff         = write_package[start].buff;
    nsamps       = write_package[start].nsamps;
    cc           = write_package[start].cc;
    first_packet = write_package[start].first_packet;
    last_packet  = write_package[start].last_packet;
    flags_gpio    = write_package[start].flags_gpio;
    write_thread->start = (write_thread->start + 1)% MAX_WRITE_THREAD_PACKAGE;
    write_thread->count_write--;
    pthread_mutex_unlock(&write_thread->mutex_write);
    /*if(write_thread->count_write != 0){
      LOG_W(HW,"count write = %d, start = %d, end = %d\n", write_thread->count_write, write_thread->start, write_thread->end);
    }*/

        nsamps2 = (nsamps+7)>>3;
        simde__m256i buff_tx[cc < 2 ? 2 : cc][nsamps2];

        // bring RX data into 12 LSBs for softmodem RX
        for (int i = 0; i < cc; i++) {
          for (int j = 0; j < nsamps2; j++) {
            if ((((uintptr_t) buff[i])&0x1F)==0) {
              buff_tx[i][j] = simde_mm256_slli_epi16(((simde__m256i *)buff[i])[j], 4);
            }
            else
            {
              simde__m256i tmp = simde_mm256_loadu_si256(((simde__m256i *)buff[i]) + j);
              buff_tx[i][j] = simde_mm256_slli_epi16(tmp,4);
            }
          }
        }

    r->tx_radio_chain->tx_md.has_time_spec  = true;
    r->tx_radio_chain->tx_md.start_of_burst = (r->tx_count==0) ? true : first_packet;
    r->tx_radio_chain->tx_md.end_of_burst   = last_packet;
    r->tx_radio_chain->tx_md.time_spec      = uhd::time_spec_t::from_ticks(timestamp, r->sample_rate);
    LOG_D(PHY,"usrp_tx_write: tx_count %llu SoB %d, EoB %d, TS %llu\n",(unsigned long long)r->tx_count,
                                                                       r->tx_radio_chain->tx_md.start_of_burst,
                                                                       r->tx_radio_chain->tx_md.end_of_burst,
                                                                       (unsigned long long)timestamp); 
    r->tx_count++;

    // bit 3 enables gpio (for backward compatibility)
    if (flags_gpio&0x1000) {
      // push GPIO bits 
// ######################## set_command_time ??? ########################
      // s->usrp->set_command_time(s->tx_md.time_spec);
      r->tx_radio_chain->radio_ctrl->set_gpio_attr(r->gpio_bank, "OUT", flags_gpio);
      // s->usrp->clear_command_time();
    }

    if (cc>1) {
      std::vector<void *> buff_ptrs;

      for (int i=0; i<cc; i++)
        buff_ptrs.push_back(&(((int16_t *)buff_tx[i])[0]));

      ret = (int)r->tx_radio_chain->tx_streamer->send(buff_ptrs, nsamps, r->tx_radio_chain->tx_md);
    }
    else {
      ret = (int)r->tx_radio_chain->tx_streamer->send(&(((int16_t *)buff_tx[0])[0]), nsamps, r->tx_radio_chain->tx_md);
    }

    T(T_USRP_TX_ANT0, T_INT(timestamp), T_BUFFER(buff_tx[0], nsamps*4));

    if (ret != nsamps) LOG_E(HW,"[xmit] tx samples %d != %d\n",ret,nsamps);
    VCD_SIGNAL_DUMPER_DUMP_VARIABLE_BY_NAME( VCD_SIGNAL_DUMPER_VARIABLES_USRP_SEND_RETURN, ret );
    VCD_SIGNAL_DUMPER_DUMP_FUNCTION_BY_NAME( VCD_SIGNAL_DUMPER_FUNCTIONS_TRX_WRITE_THREAD, 0 );

  }

  return NULL;
}

int rfnoc_trx_usrp_write_init(openair0_device *device){

  //uhd::set_thread_priority_safe(1.0);
  openair0_thread_t *write_thread = &device->write_thread;
  printf("initializing tx write thread\n");

  write_thread->start              = 0;
  write_thread->end                = 0;
  write_thread->count_write        = 0;
  write_thread->write_thread_exit  = false;
  printf("end of tx write thread\n");
  pthread_mutex_init(&write_thread->mutex_write, NULL);
  pthread_cond_init(&write_thread->cond_write, NULL);
  threadCreate(&write_thread->pthread_write,
               rfnoc_trx_usrp_write_thread,
               (void *)device,
               (char*)"rfnoc_trx_usrp_write_thread",
               -1,
               OAI_PRIORITY_RT_MAX);
  return(0);
}

static void rfnoc_trx_usrp_write_reset(openair0_thread_t *wt) {
  pthread_mutex_lock(&wt->mutex_write);
  wt->count_write = 1;
  wt->write_thread_exit = true;
  pthread_cond_signal(&wt->cond_write);
  pthread_mutex_unlock(&wt->mutex_write);
  void *retval = NULL;
  pthread_join(wt->pthread_write, &retval);
  LOG_I(HW, "stopped USRP write thread\n");
}

//---------------------end-------------------------

/*! \brief Receive samples from hardware.
 * Read \ref nsamps samples from each channel to buffers. buff[0] is the array for
 * the first channel. *ptimestamp is the time at which the first sample
 * was received.
 * \param device the hardware to use
 * \param[out] ptimestamp the time at which the first sample was received.
 * \param[out] buff An array of pointers to buffers for received samples. The buffers must be large enough to hold the number of samples \ref nsamps.
 * \param nsamps Number of samples. One sample is 2 byte I + 2 byte Q => 4 byte.
 * \param antenna_id Index of antenna for which to receive samples
 * \returns the number of sample read
*/
static int rfnoc_trx_usrp_read(openair0_device *device, openair0_timestamp *ptimestamp, void **buff, int nsamps, int cc) {
  rfnoc_state_t *r = (rfnoc_state_t *)device->priv;
  int samples_received=0;
  int nsamps2; // aligned to upper 32 or 16 byte boundary
  nsamps2 = (nsamps+7)>>3;
  simde__m256i buff_tmp[cc < 2 ? 2 : cc][nsamps2];
  static int read_count = 0;
  int rxshift;
  switch (device->type) {
     case USRP_B200_DEV:
        rxshift=4;
        break;
     case USRP_X300_DEV:
     case USRP_N300_DEV:
     case USRP_X400_DEV:
        rxshift=2;
        break;
     default:
       AssertFatal(1==0,"Shouldn't be here\n");
  }

  samples_received=0;
  while (samples_received != nsamps) {

    if (cc>1) {
      // receive multiple channels (e.g. RF A and RF B)
      std::vector<void *> buff_ptrs;

      for (int i=0; i<cc; i++) buff_ptrs.push_back(buff_tmp[i]+samples_received);
      samples_received += r->rx_radio_chain->rx_streamer->recv(buff_ptrs,
                                                               nsamps-samples_received,
                                                               r->rx_radio_chain->rx_md);
    } else {
      // receive a single channel (e.g. from connector RF A)

      samples_received += r->rx_radio_chain->rx_streamer->recv((void*)((int32_t*)buff_tmp[0]+samples_received),
                                             nsamps-samples_received, r->rx_radio_chain->rx_md);
    }
    if  ((r->wait_for_first_pps == 0) && (r->rx_radio_chain->rx_md.error_code!=uhd::rx_metadata_t::ERROR_CODE_NONE))
      break;

    if ((r->wait_for_first_pps == 1) && (samples_received != nsamps)) {
      printf("sleep...\n"); //usleep(100);
    }
  }
  if (samples_received == nsamps) r->wait_for_first_pps=0;

  // bring RX data into 12 LSBs for softmodem RX
  for (int i=0; i<cc; i++) {
    for (int j = 0; j < nsamps2; j++) {
      // FK: in some cases the buffer might not be 32 byte aligned, so we cannot use avx2

      if ((((uintptr_t) buff[i])&0x1F)==0) {
        ((simde__m256i *)buff[i])[j] = simde_mm256_srai_epi16(buff_tmp[i][j], rxshift);
      } else {
        simde__m256i tmp = simde_mm256_srai_epi16(buff_tmp[i][j], rxshift);
        simde_mm256_storeu_si256(((simde__m256i *)buff[i]) + j, tmp);
      }
    }
  }

  if (samples_received < nsamps) {
    LOG_E(HW,"[recv] received %d samples out of %d\n",samples_received,nsamps);
  }

  if ( r->rx_radio_chain->rx_md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE)
    LOG_E(HW, "%s\n", r->rx_radio_chain->rx_md.to_pp_string(true).c_str());

  r->rx_count += nsamps;
  r->rx_timestamp = r->rx_radio_chain->rx_md.time_spec.to_ticks(r->sample_rate);
  *ptimestamp = r->rx_timestamp;

  // printf("rfnoc_trx_usrp_read Timestamp: %lu\n", r->rx_timestamp);

  T(T_USRP_RX_ANT0, T_INT(r->rx_timestamp), T_BUFFER(buff[0], samples_received*4));

  recplay_state_t *recPlay=device->recplay_state;

  if (device->openair0_cfg->recplay_mode == RECPLAY_RECORDMODE) { // record mode
    // Copy subframes to memory (later dump on a file)
    // The number of read samples might differ from BELL_LABS_IQ_BYTES_PER_SF
    // The number of read samples is always stored in nbBytes but the record is always of BELL_LABS_IQ_BYTES_PER_SF size
    if (recPlay->nbSamplesBlocks <= device->openair0_cfg->recplay_conf->u_sf_max &&
        recPlay->maxSizeBytes >= (recPlay->currentPtr-(uint8_t *)recPlay->ms_sample) +
        sizeof(iqrec_t) + BELL_LABS_IQ_BYTES_PER_SF) {
      iqrec_t *hdr=(iqrec_t *)recPlay->currentPtr;
      struct timespec trec;
      (void) clock_gettime(CLOCK_REALTIME, &trec);
      hdr->header = BELL_LABS_IQ_HEADER;
      hdr->ts = *ptimestamp;
      hdr->nbBytes=nsamps*4;            // real number of samples bytes
      hdr->tv_sec = trec.tv_sec;        // record secs
      hdr->tv_usec = trec.tv_nsec/1000; // record µsecs
      memcpy(hdr+1, buff[0], nsamps*4);
      recPlay->currentPtr+=sizeof(iqrec_t)+BELL_LABS_IQ_BYTES_PER_SF; // record size is constant (BELL_LABS_IQ_BYTES_PER_SF)
      recPlay->nbSamplesBlocks++;
      LOG_D(HW,"recorded %d samples, for TS %lu, shift in buffer %ld nbBytes %d nbSamplesBlocks %d\n", nsamps, hdr->ts, recPlay->currentPtr-(uint8_t *)recPlay->ms_sample, (int)hdr->nbBytes, (int)recPlay->nbSamplesBlocks);
    } else
      exit_function(__FILE__, __FUNCTION__, __LINE__, "Recording reaches max iq limit\n", OAI_EXIT_NORMAL);
  }
  read_count++;
  LOG_D(HW,"usrp_lib: returning %d samples at ts %lu read_count %d\n", samples_received, *ptimestamp, read_count); 
  return samples_received;
}

/*! \brief Set frequencies (TX/RX). Spawns a thread to handle the frequency change to not block the calling thread
 * \param device the hardware to use
 * \param openair0_cfg RF frontend parameters set by application
 * \param dummy dummy variable not used
 * \returns 0 in success
 */
int rfnoc_trx_usrp_set_freq(openair0_device *device, openair0_config_t *openair0_cfg)
{
  rfnoc_state_t *r = (rfnoc_state_t *)device->priv;
  printf("Setting USRP TX Freq %f, RX Freq %f, tune_offset: %f\n", openair0_cfg[0].tx_freq[0], openair0_cfg[0].rx_freq[0], openair0_cfg[0].tune_offset);

  uhd::tune_request_t tx_tune_req(openair0_cfg[0].tx_freq[0], openair0_cfg[0].tune_offset);
  uhd::tune_request_t rx_tune_req(openair0_cfg[0].rx_freq[0], openair0_cfg[0].tune_offset);
  r->tx_radio_chain->radio_ctrl->set_tx_frequency(openair0_cfg[0].tx_freq[0], 0); // Not Tuned 
  r->rx_radio_chain->radio_ctrl->set_rx_frequency(openair0_cfg[0].rx_freq[0], 0); // Not Tuned 

  return(0);
}

/*! \brief Set Gains (TX/RX)
 * \param device the hardware to use
 * \param openair0_cfg RF frontend parameters set by application
 * \returns 0 in success
 */
int rfnoc_trx_usrp_set_gains(openair0_device *device,
                             openair0_config_t *openair0_cfg) {
  rfnoc_state_t *r = (rfnoc_state_t *)device->priv;
  ::uhd::gain_range_t gain_range_tx = r->tx_radio_chain->radio_ctrl->get_tx_gain_range(0);
  r->tx_radio_chain->radio_ctrl->set_tx_gain(gain_range_tx.stop()-openair0_cfg[0].tx_gain[0],0);
  ::uhd::gain_range_t gain_range = r->rx_radio_chain->radio_ctrl->get_rx_gain_range(0);

  // limit to maximum gain
  if (openair0_cfg[0].rx_gain[0]-openair0_cfg[0].rx_gain_offset[0] > gain_range.stop()) {
    LOG_E(HW,"RX Gain 0 too high, reduce by %f dB\n",
          openair0_cfg[0].rx_gain[0]-openair0_cfg[0].rx_gain_offset[0] - gain_range.stop());
    int gain_diff = gain_range.stop() - (openair0_cfg[0].rx_gain[0] - openair0_cfg[0].rx_gain_offset[0]);
    return gain_diff;
  }

  r->rx_radio_chain->radio_ctrl->set_rx_gain(openair0_cfg[0].rx_gain[0]-openair0_cfg[0].rx_gain_offset[0], 0);
  LOG_I(HW,"Setting USRP RX gain to %f (rx_gain %f,gain_range.stop() %f)\n",
        openair0_cfg[0].rx_gain[0]-openair0_cfg[0].rx_gain_offset[0],
        openair0_cfg[0].rx_gain[0],gain_range.stop());
  return(0);
}

/*! \brief Stop USRP
 * \param card refers to the hardware index to use
 */
int rfnoc_trx_usrp_stop(openair0_device *device) {
  return(0);
}

/*! \brief print the USRP statistics
* \param device the hardware to use
* \returns  0 on success
*/
int rfnoc_trx_usrp_get_stats(openair0_device *device) {
  return(0);
}

/*! \brief Reset the USRP statistics
 * \param device the hardware to use
 * \returns  0 on success
 */
int rfnoc_trx_usrp_reset_stats(openair0_device *device) {
  return(0);
}

extern "C" {

// #define LPI
// #define LPIS 
#if defined(LPI) || defined(LPIS) 
  #define RFNOC_CODING  
#else
  #define OAI_CODING
#endif

int set_radio_properties(rfnoc_state_t* r, 
                         openair0_device *device,
                         openair0_config_t *openair0_cfg) 
{
  std::string args;

  if (openair0_cfg[0].sdr_addrs == NULL) {
    args = "type=b200";
  } else {
    args = openair0_cfg[0].sdr_addrs;
  }

  uhd::device_addrs_t device_adds = uhd::device::find(args);

  std::string type_str, product_str;
  if (args.find("addr0") != std::string::npos) {
    type_str = "type0";
    product_str = "product0";
  }
  else {
    type_str = "type";
    product_str = "product";
  }
  
  LOG_I(HW,"Found USRP %s\n", device_adds[0].get(type_str).c_str());
  double usrp_master_clock;

  if (device_adds[0].get(type_str) == "b200") {
    device->type = USRP_B200_DEV;
    usrp_master_clock = 30.72e6;
    args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);
    args += ",num_send_frames=256,num_recv_frames=256, send_frame_size=7680, recv_frame_size=7680" ;
  }

  if (device_adds[0].get(type_str) == "n3xx") {
    const std::string product = device_adds[0].get(product_str);
    printf("Found USRP %s\n", product.c_str());
    device->type=USRP_N300_DEV;
    if (product == "n320")
      usrp_master_clock = 245.76e6; // N320 does not support 122.88e6 master clock rate
    else
      usrp_master_clock = 122.88e6;
    args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);

    if ( 0 != system("sysctl -w net.core.rmem_max=62500000 net.core.wmem_max=62500000") )
      LOG_W(HW,"Can't set kernel parameters for N3x0\n");
  }

  if (device_adds[0].get(type_str) == "x300") {
    printf("Found USRP x300\n");
    device->type=USRP_X300_DEV;
    usrp_master_clock = 184.32e6;
    args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);

    // USRP recommended: https://files.ettus.com/manual/page_usrp_x3x0_config.html
    if ( 0 != system("sysctl -w net.core.rmem_max=33554432 net.core.wmem_max=33554432") )
      LOG_W(HW,"Can't set kernel parameters for X3xx\n");
  }

  if (device_adds[0].get(type_str) == "x4xx") {
    printf("Found USRP x400\n");
    device->type = USRP_X400_DEV;
    usrp_master_clock = 245.76e6;
    args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);

    // https://kb.ettus.com/USRP_Host_Performance_Tuning_Tips_and_Tricks
    if (0 != system("sysctl -w net.core.rmem_max=62500000 net.core.wmem_max=62500000"))
      LOG_W(HW, "Can't set kernel parameters for X4x0\n");
  }

  int bw_gain_adjust=0;
  int choffset = 0;

  printf("args.find(time_source)==std::string::npos %d\n", args.find("time_source")==std::string::npos);
    
  if (args.find("clock_source")==std::string::npos) {
      if (openair0_cfg[0].clock_source == internal) {
        for (size_t i = 0; i < r->graph->get_num_mboards(); ++i) {
          r->graph->get_mb_controller(i)->set_clock_source("internal");
        }
        LOG_I(HW,"Setting clock source to internal\n");
      } else if (openair0_cfg[0].clock_source == external ) {
        for (size_t i = 0; i < r->graph->get_num_mboards(); ++i) {
          r->graph->get_mb_controller(i)->set_clock_source("external");
        }
        LOG_I(HW,"Setting clock source to external\n");
      } else if (openair0_cfg[0].clock_source==gpsdo) {
        for (size_t i = 0; i < r->graph->get_num_mboards(); ++i) {
          r->graph->get_mb_controller(i)->set_clock_source("gpsdo");
        }
        LOG_I(HW,"Setting clock source to gpsdo\n");
      } else {
        LOG_W(HW,"Clock source set neither in usrp_args nor on command line, using default!\n");
      }
  } else {
    if (openair0_cfg[0].clock_source != unset) {
      LOG_W(HW,"Clock source set in both usrp_args and in clock_source, ingnoring the latter!\n");
    }
  }

  if (args.find("time_source")==std::string::npos) {
    if (openair0_cfg[0].time_source == internal) {
      for (size_t i = 0; i < r->graph->get_num_mboards(); ++i) {
        r->graph->get_mb_controller(i)->set_time_source("internal");
      }
      LOG_I(HW,"Setting time source to internal\n");
    } else if (openair0_cfg[0].time_source == external ) {
      for (size_t i = 0; i < r->graph->get_num_mboards(); ++i) {
        r->graph->get_mb_controller(i)->set_time_source("external");
      }
      LOG_I(HW,"Setting time source to external\n");
    } else if (openair0_cfg[0].time_source==gpsdo) {
      for (size_t i = 0; i < r->graph->get_num_mboards(); ++i) {
        r->graph->get_mb_controller(i)->set_time_source("gpsdo");
      }
      LOG_I(HW,"Setting time source to gpsdo\n");
    } else {
      LOG_W(HW,"Time source set neither in usrp_args nor on command line, using default!\n");
    }
  } else {
    if (openair0_cfg[0].clock_source != unset) {
      LOG_W(HW,"Time source set in both usrp_args and in time_source, ingnoring the latter!\n");
    }
  }

  for (size_t i = 0; i < r->graph->get_num_mboards(); i++) {
    if (r->graph->get_mb_controller(i)->get_clock_source() == "gpsdo") {
      // s->use_gps = 1;  
      if (sync_to_gps_rfnoc(device, r)==EXIT_SUCCESS) {
        LOG_I(HW,"USRP synced with GPS!\n");
      } else {
        LOG_I(HW,"USRP fails to sync with GPS. Exiting.\n");
        exit(EXIT_FAILURE);
      }
    } else {
      if (r->graph->get_mb_controller(i)->get_time_source() == "external") {
        // usrp_sync_pps(s);
      } else {
        for (size_t k = 0; k < r->graph->get_mb_controller(i)->get_num_timekeepers(); k++)
          r->graph->get_mb_controller(i)->get_timekeeper(k)->set_time_next_pps(uhd::time_spec_t(0.0)); // DEBUG
      }  
      if (r->graph->get_mb_controller(i)->get_clock_source() == "external") {
        if (check_ref_locked_rfnoc(r, 0)) {
          LOG_I(HW,"USRP locked to external reference!\n");
        } else {
          LOG_I(HW,"Failed to lock to external reference. Exiting.\n");
          exit(EXIT_FAILURE);
        }
      }
    }
  } 

  if (device->type==USRP_X300_DEV) {
    openair0_cfg[0].rx_gain_calib_table = calib_table_rfnoc_x310;
    std::cerr << "-- Using calibration table: calib_table_rfnoc_x310" << std::endl;
  }

  if (device->type==USRP_N300_DEV) {
    openair0_cfg[0].rx_gain_calib_table = calib_table_rfnoc_n310;
    std::cerr << "-- Using calibration table: calib_table_rfnoc_n310" << std::endl;
  }

  if (device->type == USRP_X400_DEV) {
    openair0_cfg[0].rx_gain_calib_table = calib_table_rfnoc_none;
    std::cerr << "-- Using calibration table: calib_table_rfnoc_none" << std::endl;
  }

  if (device->type==USRP_N300_DEV || device->type==USRP_X300_DEV || device->type==USRP_X400_DEV) {
    LOG_I(HW,"%s() sample_rate:%u\n", __FUNCTION__, (int)openair0_cfg[0].sample_rate);

    switch ((int)openair0_cfg[0].sample_rate) {
      case 245760000:
        openair0_cfg[0].tx_sample_advance = 15; 
        openair0_cfg[0].tx_bw = 200e6;
        openair0_cfg[0].rx_bw = 200e6;
        break;

      case 184320000:
        openair0_cfg[0].tx_sample_advance = 15; 
        openair0_cfg[0].tx_bw = 100e6;
        openair0_cfg[0].rx_bw = 100e6;
        break;

      case 122880000:
        openair0_cfg[0].tx_sample_advance     = 15; 
        openair0_cfg[0].tx_bw                 = 80e6;
        openair0_cfg[0].rx_bw                 = 80e6;
        break;

      case 92160000:
        openair0_cfg[0].tx_sample_advance     = 15; 
        break;

      case 61440000:
        openair0_cfg[0].tx_sample_advance     = 15;
        openair0_cfg[0].tx_bw                 = 40e6;
        openair0_cfg[0].rx_bw                 = 40e6;
        break;

      case 46080000:
        openair0_cfg[0].tx_sample_advance     = 15;
        openair0_cfg[0].tx_bw                 = 40e6;
        openair0_cfg[0].rx_bw                 = 40e6;
        break;

      case 30720000:
        openair0_cfg[0].tx_sample_advance     = 15;
        openair0_cfg[0].tx_bw                 = 20e6;
        openair0_cfg[0].rx_bw                 = 20e6;
        break;

      case 23040000:
        openair0_cfg[0].tx_sample_advance     = 15;
        openair0_cfg[0].tx_bw                 = 20e6;
        openair0_cfg[0].rx_bw                 = 20e6;
        break;

      case 15360000:
        openair0_cfg[0].tx_sample_advance     = 45;
        openair0_cfg[0].tx_bw                 = 10e6;
        openair0_cfg[0].rx_bw                 = 10e6;
        break;

      case 7680000:
        openair0_cfg[0].tx_sample_advance     = 50;
        openair0_cfg[0].tx_bw                 = 5e6;
        openair0_cfg[0].rx_bw                 = 5e6;
        break;

      case 1920000:
        openair0_cfg[0].tx_sample_advance     = 50;
        openair0_cfg[0].tx_bw                 = 1.25e6;
        openair0_cfg[0].rx_bw                 = 1.25e6;
        break;

      default:
        LOG_E(HW,"Error: unknown sampling rate %f\n",openair0_cfg[0].sample_rate);
        exit(-1);
        break;
    }
  }

  int num_of_rx_channels = 0; // s->usrp->get_rx_num_channels()
  int num_of_tx_channels = 0; // s->usrp->get_tx_num_channels()
  if (device->type==USRP_X400_DEV) {
    num_of_rx_channels = 4;
    num_of_tx_channels = 4;
  } else {
    num_of_rx_channels = 1;
    num_of_tx_channels = 4;
  } 

  for(int i=0; i< num_of_rx_channels; i++) { 
    openair0_config_t *cfg = &openair0_cfg[0];
    if (i < cfg->rx_num_channels) {
      r->rx_radio_chain->ddc_ctrl->set_output_rate(cfg->sample_rate, i);
      uhd::tune_request_t rx_tune_req(cfg->rx_freq[i], cfg->tune_offset);
      r->rx_radio_chain->radio_ctrl->set_rx_frequency(cfg->rx_freq[i], i+choffset); // Not Tune 
      set_rx_gain_offset_rfnoc(cfg, i, bw_gain_adjust);
      ::uhd::gain_range_t gain_range = r->rx_radio_chain->radio_ctrl->get_rx_gain_range(i+choffset);
      double gain = cfg->rx_gain[i] - cfg->rx_gain_offset[i];
      if ( gain > gain_range.stop())  {
        LOG_E(HW, "RX Gain too high, lower by %f dB\n", gain - gain_range.stop());
        gain = gain_range.stop();
      }
      r->rx_radio_chain->radio_ctrl->set_rx_gain(gain,i+choffset);
      LOG_I(HW,
            "RX Gain %d %f (%f) => %f (max %f)\n",
            i,
            cfg->rx_gain[i],
            cfg->rx_gain_offset[i],
            cfg->rx_gain[i] - cfg->rx_gain_offset[i],
            gain_range.stop());
    }
  }

  for(int i=0; i< num_of_tx_channels; i++) {
    ::uhd::gain_range_t gain_range_tx = r->tx_radio_chain->radio_ctrl->get_tx_gain_range(i);

    if (i<openair0_cfg[0].tx_num_channels) {
      r->tx_radio_chain->duc_ctrl->set_input_rate(openair0_cfg[0].sample_rate, i);
      uhd::tune_request_t tx_tune_req(openair0_cfg[0].tx_freq[i],
                                      openair0_cfg[0].tune_offset);
      r->tx_radio_chain->radio_ctrl->set_tx_frequency(openair0_cfg[0].tx_freq[i], i+choffset); // Not Tune 
      r->tx_radio_chain->radio_ctrl->set_tx_gain(gain_range_tx.stop()-openair0_cfg[0].tx_gain[i],i+choffset);
      LOG_I(HW,"USRP TX_GAIN:%3.2lf gain_range:%3.2lf tx_gain:%3.2lf\n", gain_range_tx.stop()-openair0_cfg[0].tx_gain[i], gain_range_tx.stop(), openair0_cfg[0].tx_gain[i]);
    }
  }

  for (int i = 0; i < (int)r->graph->get_num_mboards(); i++) {  
    LOG_I(HW,"Actual master clock: %fMHz...\n", r->rx_radio_chain->radio_ctrl->get_rate() / 1e6);
    LOG_I(HW,"Actual clock source %s for %d. mboard...\n",r->graph->get_mb_controller(i)->get_clock_source().c_str(), i);
    LOG_I(HW,"Actual time source %s for %d. mboard...\n",r->graph->get_mb_controller(i)->get_clock_source().c_str(), i);
  }

  uhd::stream_args_t stream_args_rx("sc16", "sc16");
  for (int i = 0; i<openair0_cfg[0].rx_num_channels; i++) {
    LOG_I(HW,"setting rx channel %d\n",i+choffset);
    stream_args_rx.channels.push_back(i+choffset);
  }
  r->rx_radio_chain->rx_streamer = r->graph->create_rx_streamer(1, stream_args_rx);
  stream_args_rx.args["spp"] = str(boost::format("%d") % 4000 );

  int samples=openair0_cfg[0].sample_rate;
  size_t max=r->rx_radio_chain->rx_streamer->get_max_num_samps();
  samples/=10000;
  LOG_I(HW,"RF board max packet size %zu, size for 100µs jitter %d \n", max, samples);

  // if ( samples < max ) {
  //   stream_args_rx.args["spp"] = str(boost::format("%d") % samples );
  // }

  LOG_I(HW,"rx_max_num_samps %zu\n",
        r->rx_radio_chain->rx_streamer->get_max_num_samps());

  uhd::stream_args_t stream_args_tx("sc16", "sc16");

  for (int i = 0; i<openair0_cfg[0].tx_num_channels; i++)
    stream_args_tx.channels.push_back(i+choffset);

  r->tx_radio_chain->tx_streamer = r->graph->create_tx_streamer(1, stream_args_tx);
  stream_args_tx.args["spp"] = str(boost::format("%d") % 4000 );

  /* Setting TX/RX BW after streamers are created due to USRP calibration issue */
  // N310 with UHD >= 4.2.0 has issues with changing the BW, which is a NOP on N310 in earlier versions
  // see also: https://github.com/EttusResearch/uhd/issues/644
  if (device->type != USRP_N300_DEV) {
    for(int i=0; i<num_of_tx_channels && i<openair0_cfg[0].tx_num_channels; i++) 
      r->tx_radio_chain->radio_ctrl->set_tx_bandwidth(openair0_cfg[0].tx_bw,i+choffset);

    for(int i=0; i<num_of_rx_channels && i<openair0_cfg[0].rx_num_channels; i++) 
      r->rx_radio_chain->radio_ctrl->set_rx_bandwidth(openair0_cfg[0].rx_bw,i+choffset);
  }

  for (int i=0; i<openair0_cfg[0].rx_num_channels; i++) {
    LOG_I(HW,"RX Channel %d\n",i);
    LOG_I(HW,"  Actual RX sample rate: %fMSps...\n",r->rx_radio_chain->ddc_ctrl->get_output_rate(i)/1e6);
    LOG_I(HW,"  Actual RX frequency: %fGHz...\n", r->rx_radio_chain->radio_ctrl->get_rx_frequency(i+choffset)/1e9);
    LOG_I(HW,"  Actual RX gain: %f...\n", r->rx_radio_chain->radio_ctrl->get_rx_gain(i+choffset));
    LOG_I(HW,"  Actual RX bandwidth: %fM...\n", r->rx_radio_chain->radio_ctrl->get_rx_bandwidth(i+choffset)/1e6);
    LOG_I(HW,"  Actual RX antenna: %s...\n", r->rx_radio_chain->radio_ctrl->get_rx_antenna(i+choffset).c_str());
  }

  for (int i=0; i<openair0_cfg[0].tx_num_channels; i++) {
    LOG_I(HW,"TX Channel %d\n",i);
    LOG_I(HW,"  Actual TX sample rate: %fMSps...\n", r->tx_radio_chain->duc_ctrl->get_input_rate(i)/1e6);
    LOG_I(HW,"  Actual TX frequency: %fGHz...\n", r->tx_radio_chain->radio_ctrl->get_tx_frequency(i+choffset)/1e9);
    LOG_I(HW,"  Actual TX gain: %f...\n", r->tx_radio_chain->radio_ctrl->get_tx_gain(i+choffset));
    LOG_I(HW,"  Actual TX bandwidth: %fM...\n", r->tx_radio_chain->radio_ctrl->get_tx_bandwidth(i+choffset)/1e6);
    LOG_I(HW,"  Actual TX antenna: %s...\n", r->tx_radio_chain->radio_ctrl->get_tx_antenna(i+choffset).c_str());
    LOG_I(HW,"  Actual TX packet size: %lu\n",r->tx_radio_chain->tx_streamer->get_max_num_samps());
  }
  

//   std::cout << boost::format("Using Device: %s") % s->usrp->get_pp_string() << std::endl;
//   LOG_I(HW,"Device timestamp: %f...\n", s->usrp->get_time_now().get_real_secs());
  device->trx_write_func = rfnoc_trx_usrp_write;
  device->trx_read_func  = rfnoc_trx_usrp_read;
  r->sample_rate = openair0_cfg[0].sample_rate;

  // TODO:
  // init tx_forward_nsamps based usrp_time_offset ex
  r->tx_forward_nsamps = 0;
  if(rfnoc_is_equal(r->sample_rate, (double)30.72e6))
    r->tx_forward_nsamps  = 176;

  if(rfnoc_is_equal(r->sample_rate, (double)15.36e6))
    r->tx_forward_nsamps = 90;

  if(rfnoc_is_equal(r->sample_rate, (double)7.68e6))
    r->tx_forward_nsamps = 50;
  (void)r->tx_forward_nsamps;

  recplay_state_t *recPlay=device->recplay_state;

  if (recPlay != NULL) { // record mode
    recPlay->maxSizeBytes=openair0_cfg[0].recplay_conf->u_sf_max *
                            (sizeof(iqrec_t)+BELL_LABS_IQ_BYTES_PER_SF);
    recPlay->ms_sample = (iqrec_t *) malloc(recPlay->maxSizeBytes);
    recPlay->currentPtr= (uint8_t *)recPlay->ms_sample;

    if (recPlay->ms_sample == NULL) {
      std::cerr<< "Memory allocation failed for subframe record or replay mode." << std::endl;
      exit(-1);
    }
  }
  return 0;

} 

rfnoc_state_t*
rfnoc_init(openair0_device *device, openair0_config_t *openair0_cfg) {
    const std::string so_path = "/home/oguz/RfNoC_Project/rfnoc_ws/rfnoc-tutorial/build/lib/libgnuradio-tutorial.so";
    preload_library(so_path);

    rfnoc_state_t* r = new rfnoc_state_t();
    r->coding_chain = new rfnoc_coding_chain_t();
    r->decoding_chain = new rfnoc_decoding_chain_t();
    r->rx_radio_chain = new rfnoc_radio_chain_t();
    r->tx_radio_chain = new rfnoc_radio_chain_t();

    LOG_I(HW, "openair0_cfg[0].sdr_addrs == '%s'\n", openair0_cfg[0].sdr_addrs);
    LOG_I(HW, "openair0_cfg[0].clock_source == '%d' (internal = %d, external = %d)\n", openair0_cfg[0].clock_source,internal,external);

    if ( device->priv == NULL) {
      // r=(rfnoc_state_t *)calloc(1, sizeof(rfnoc_state_t));
      device->priv=r;
      AssertFatal( r!=NULL,"USRP device: memory allocation failure\n");
    } else {
      LOG_E(HW, "multiple device init detected\n");
      return 0;
    }
    
    device->openair0_cfg = openair0_cfg;
    device->trx_start_func = rfnoc_trx_usrp_start;
    device->trx_get_stats_func = rfnoc_trx_usrp_get_stats;
    device->trx_reset_stats_func = rfnoc_trx_usrp_reset_stats;
    device->trx_end_func   = rfnoc_trx_usrp_end;
    device->trx_stop_func  = rfnoc_trx_usrp_stop;
    device->trx_set_freq_func = rfnoc_trx_usrp_set_freq;
    device->trx_set_gains_func   = rfnoc_trx_usrp_set_gains;
    device->trx_write_init = rfnoc_trx_usrp_write_init;

    int vers=0,subvers=0,subsubvers=0;

    if (device->openair0_cfg->recplay_mode == RECPLAY_RECORDMODE) {
      std::cerr << "USRP device initialized in subframes record mode" << std::endl;
    }

    sscanf(uhd::get_version_string().c_str(),"%d.%d.%d",&vers,&subvers,&subsubvers);
    LOG_I(HW,"UHD version %s (%d.%d.%d)\n",
          uhd::get_version_string().c_str(),vers,subvers,subsubvers);
    std::string args,tx_subdev,rx_subdev;

    if (openair0_cfg[0].sdr_addrs == NULL) {
      args = "type=b200";
    } else {
      args = openair0_cfg[0].sdr_addrs;
      LOG_I(HW,"Checking for USRP with args %s\n",openair0_cfg[0].sdr_addrs);
    }

    uhd::device_addrs_t device_adds = uhd::device::find(args);

    if (device_adds.size() == 0) {
      LOG_E(HW,"No USRP Device Found.\n ");
      free(r);
      return NULL;
    } else if (device_adds.size() > 1) {
      LOG_E(HW,"More than one USRP Device Found. Please specify device more precisely in config file.\n");
      free(r);
      return NULL;
    }

    std::string type_str, product_str;
    if (args.find("addr0") != std::string::npos) {
      type_str = "type0";
      product_str = "product0";
    }
    else {
      type_str = "type";
      product_str = "product";
    }
    
    LOG_I(HW,"Found USRP %s\n", device_adds[0].get(type_str).c_str());
    double usrp_master_clock;

    if (device_adds[0].get(type_str) == "b200") {
      device->type = USRP_B200_DEV;
      usrp_master_clock = 30.72e6;
      args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);
      args += ",num_send_frames=256,num_recv_frames=256, send_frame_size=7680, recv_frame_size=7680" ;
    }

    if (device_adds[0].get(type_str) == "n3xx") {
      const std::string product = device_adds[0].get(product_str);
      printf("Found USRP %s\n", product.c_str());
      device->type=USRP_N300_DEV;
      if (product == "n320")
        usrp_master_clock = 245.76e6; // N320 does not support 122.88e6 master clock rate
      else
        usrp_master_clock = 122.88e6;
      args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);

      if ( 0 != system("sysctl -w net.core.rmem_max=62500000 net.core.wmem_max=62500000") )
        LOG_W(HW,"Can't set kernel parameters for N3x0\n");
    }

    if (device_adds[0].get(type_str) == "x300") {
      printf("Found USRP x300\n");
      device->type=USRP_X300_DEV;
      usrp_master_clock = 184.32e6;
      args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);

      // USRP recommended: https://files.ettus.com/manual/page_usrp_x3x0_config.html
      if ( 0 != system("sysctl -w net.core.rmem_max=33554432 net.core.wmem_max=33554432") )
        LOG_W(HW,"Can't set kernel parameters for X3xx\n");
    }

    if (device_adds[0].get(type_str) == "x4xx") {
      printf("Found USRP x400\n");
      device->type = USRP_X400_DEV;
      usrp_master_clock = 245.76e6;
      args += boost::str(boost::format(",master_clock_rate=%f") % usrp_master_clock);

      // https://kb.ettus.com/USRP_Host_Performance_Tuning_Tips_and_Tricks
      if (0 != system("sysctl -w net.core.rmem_max=62500000 net.core.wmem_max=62500000"))
        LOG_W(HW, "Can't set kernel parameters for X4x0\n");
    }

    args += ",spp=1024" ;

    r->graph = uhd::rfnoc::rfnoc_graph::make(args);

    std::string format = "sc16";
    std::string streamargs = "";
    uhd::device_addr_t streamer_args(streamargs);
    uhd::stream_args_t stream_args(format, "sc16");
 
  ///////////////////////////// Coding Chain /////////////////////////////  
  stream_args.args = streamer_args;
  r->coding_chain->tx_streamer = r->graph->create_tx_streamer(1, stream_args);
  r->coding_chain->rx_streamer = r->graph->create_rx_streamer(1, stream_args);

  uhd::rfnoc::block_id_t lpis_nr_block_ctrl_id("0/lpis_encode_nr#0");
  r->coding_chain->lpis_nr_ctrl = r->graph->get_block<uhd::rfnoc::lpis_encode_nr_block_ctrl>(lpis_nr_block_ctrl_id);
  r->graph->connect(r->coding_chain->tx_streamer, 0, lpis_nr_block_ctrl_id, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  r->graph->connect(lpis_nr_block_ctrl_id, 0, r->coding_chain->rx_streamer, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));

  r->coding_chain->tx_md.start_of_burst = false;
  r->coding_chain->tx_md.end_of_burst = false;

  ///////////////////////////// Decoding Chain ///////////////////////////// 
  stream_args.args = streamer_args;
  r->decoding_chain->tx_streamer = r->graph->create_tx_streamer(1, stream_args);
  r->decoding_chain->rx_streamer = r->graph->create_rx_streamer(1, stream_args);

  uhd::rfnoc::block_id_t lpi_decoder_block_ctrl_id("0/lpi_decoder_nr#0");
  r->decoding_chain->lpi_decoder_block_ctrl = r->graph->get_block<uhd::rfnoc::lpi_decoder_nr_block_ctrl>(lpi_decoder_block_ctrl_id);
  r->graph->connect(r->decoding_chain->tx_streamer, 0, lpi_decoder_block_ctrl_id, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  r->graph->connect(lpi_decoder_block_ctrl_id, 0, r->decoding_chain->rx_streamer, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));

  r->decoding_chain->tx_md.start_of_burst = false;
  r->decoding_chain->tx_md.end_of_burst = false;

  ///////////////////////////// Radio Chain /////////////////////////////  
  uhd::rfnoc::block_id_t radio_ctrl_id("0/Radio#0");
  r->rx_radio_chain->radio_ctrl = r->graph->get_block<uhd::rfnoc::radio_control>(radio_ctrl_id);
  r->tx_radio_chain->radio_ctrl = r->graph->get_block<uhd::rfnoc::radio_control>(radio_ctrl_id);

  uhd::rfnoc::block_id_t ddc_ctrl_id("0/DDC#0");
  r->rx_radio_chain->ddc_ctrl = r->graph->get_block<uhd::rfnoc::ddc_block_control>(ddc_ctrl_id);
  uhd::rfnoc::block_id_t duc_ctrl_id("0/DUC#0");
  r->tx_radio_chain->duc_ctrl = r->graph->get_block<uhd::rfnoc::duc_block_control>(duc_ctrl_id);
  set_radio_properties(r, device, openair0_cfg);
  //////////////////////////// Tx Radio Chain /////////////////////////////  
  r->graph->connect(r->tx_radio_chain->tx_streamer, 0, duc_ctrl_id, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  r->graph->connect(duc_ctrl_id, 0, r->tx_radio_chain->radio_ctrl->get_block_id(), 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  //////////////////////////// Rx Radio Chain /////////////////////////////  
  r->graph->connect(r->rx_radio_chain->radio_ctrl->get_block_id(), 0, ddc_ctrl_id, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  r->graph->connect(ddc_ctrl_id, 0, r->rx_radio_chain->rx_streamer, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));

  r->graph->commit();
  disp_rfnoc_active_connection(r);

    return r;
}

rfnoc_state_t*
rfnoc_rfsim_init(openair0_device *device, openair0_config_t *openair0_cfg) {
  const std::string so_path = "/home/oguz/RfNoC_Project/rfnoc_ws/rfnoc-tutorial/build/lib/libgnuradio-tutorial.so";
  preload_library(so_path);

  rfnoc_state_t* r = new rfnoc_state_t();
  r->coding_chain = new rfnoc_coding_chain_t();
  r->decoding_chain = new rfnoc_decoding_chain_t();
  r->rx_radio_chain = new rfnoc_radio_chain_t();
  r->tx_radio_chain = new rfnoc_radio_chain_t();

  r->graph = uhd::rfnoc::rfnoc_graph::make("addr=192.168.10.2, spp=1024");

  std::string format = "sc16";
  std::string streamargs = "";
  uhd::device_addr_t streamer_args(streamargs);
  uhd::stream_args_t stream_args(format, "sc16");
 
  ///////////////////////////// Coding Chain /////////////////////////////  
  stream_args.args = streamer_args;
  r->coding_chain->tx_streamer = r->graph->create_tx_streamer(1, stream_args);
  r->coding_chain->rx_streamer = r->graph->create_rx_streamer(1, stream_args);

  uhd::rfnoc::block_id_t lpis_nr_block_ctrl_id("0/lpis_encode_nr#0");
  r->coding_chain->lpis_nr_ctrl = r->graph->get_block<uhd::rfnoc::lpis_encode_nr_block_ctrl>(lpis_nr_block_ctrl_id);
  r->graph->connect(r->coding_chain->tx_streamer, 0, lpis_nr_block_ctrl_id, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  r->graph->connect(lpis_nr_block_ctrl_id, 0, r->coding_chain->rx_streamer, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));

  r->coding_chain->tx_md.start_of_burst = false;
  r->coding_chain->tx_md.end_of_burst = false;
  ///////////////////////////// Decoding Chain ///////////////////////////// 
  stream_args.args = streamer_args;
  r->decoding_chain->tx_streamer = r->graph->create_tx_streamer(1, stream_args);
  r->decoding_chain->rx_streamer = r->graph->create_rx_streamer(1, stream_args);

  uhd::rfnoc::block_id_t lpi_decoder_block_ctrl_id("0/lpi_decoder_nr#0");
  r->decoding_chain->lpi_decoder_block_ctrl = r->graph->get_block<uhd::rfnoc::lpi_decoder_nr_block_ctrl>(lpi_decoder_block_ctrl_id);
  r->graph->connect(r->decoding_chain->tx_streamer, 0, lpi_decoder_block_ctrl_id, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));
  r->graph->connect(lpi_decoder_block_ctrl_id, 0, r->decoding_chain->rx_streamer, 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(SETUP_TIME));

  r->decoding_chain->tx_md.start_of_burst = false;
  r->decoding_chain->tx_md.end_of_burst = false;

  r->graph->commit();
  disp_rfnoc_active_connection(r);

    return r;
}

void disp_rfnoc_active_connection(rfnoc_state_t* r) {
    std::cout << "Active connections:" << std::endl;
    for (auto& edge : r->graph->enumerate_active_connections()) {
        std::cout << "* " << edge.to_string() << std::endl;
    }
}

}
