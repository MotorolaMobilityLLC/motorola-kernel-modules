/*******************************************************************************
* @file    vl53lb_hap_common_maps.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HAP_COMMON_MAPS_H__
#define __VL53LB_HAP_COMMON_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hap_device_calibration {

	struct vl53lb_hap_calibration_offset    cal_offset;

	struct vl53lb_hap_calibration_dss       cal_dss;

	struct vl53lb_hap_calibration_defect_map cal_defect_map;
};

struct vl53lb_hap_hist_data {

	struct vl53lb_hap_hist_channel_data     channel;

	struct vl53lb_hap_hist_bin_events       events;

	struct vl53lb_hap_amb_bin_events        amb;
};

struct vl53lb_hap_device_results {

	struct vl53lb_hap_hist_data             ref_hist;

	struct vl53lb_hap_hist_data             rtn_hist;

	struct vl53lb_hap_ref_hist_crc          histo_ref_crc;

	struct vl53lb_hap_rtn_hist_crc          histo_rtn_crc;

	struct vl53lb_hap_cfg_meta_data         cfg_meta;

	struct vl53lb_hap_hist_meta_data        hist_meta;

	struct vl53lb_hap_rng_meta_data         rng_meta;

	struct vl53lb_hap_xmon_edge_data        xmon_edge;

	struct vl53lb_hap_xmon_window_data      xmon_window;

	struct vl53lb_hap_xmon_phase_data       xmon_phase;

	struct vl53lb_hap_rng_target_data       xmon_target;

	struct vl53lb_hap_xmon_events_data      xmon_events;

	struct vl53lb_hap_xmon_stats_data       xmon_stats;

	struct vl53lb_hap_rng_xtalk_data        rng_xtalk;

	struct vl53lb_hap_rng_common_data       rng_common;

	struct vl53lb_hap_rng_channel_data      rtn_channel;

	struct vl53lb_hap_rng_targets_data      rtn_targets;

	struct vl53lb_hap_rng_channel_data      ref_channel;

	struct vl53lb_hap_rng_target_data       ref_target;

	struct vl53lb_hap_corr_data             corr;

	struct vl53lb_hap_phase_data            phase;

};

struct vl53lb_hap_device_cfg {

	struct vl53lb_hap_mcu_debug             mcu;

	struct vl53lb_hap_ana_delays            ana;

	struct vl53lb_hap_rdout                 rdout;

	struct vl53lb_hap_phase_cfg             cfg;

	struct vl53lb_hap_vcsel_timing          vcsel_timing;

	struct vl53lb_hap_cp_collapse           cp_collapse;

	struct vl53lb_hap_sequencing_enables    sequencing_enables;

	struct vl53lb_hap_hist_pipe_cfg         hist_pipe_cfg;

	struct vl53lb_hap_hist_pipe_cal_xtalk_rate xtalk_rate;

	struct vl53lb_hap_hist_pipe_cal_xtalk_shape xtalk_shape;

	struct vl53lb_hap_sequencing_options    sequencing_options;

	struct vl53lb_hap_vhv                   vhv;

	struct vl53lb_hap_ref_threshold         ref;

	struct vl53lb_hap_dss                   dss;

	struct vl53lb_hap_phasecal              phasecal;

	struct vl53lb_hap_notification          notification;

	struct vl53lb_hap_threshold             threshold;

	struct vl53lb_hap_timing                timing;

	struct vl53lb_hap_ui_mode               ui;

	struct vl53lb_hap_req_pll_freq          pll_freq;

	struct vl53lb_hap_htol                  htol;
};

struct vl53lb_hap_algo_input {

	struct vl53lb_hap_device_cfg            cfg;

	struct vl53lb_hap_device_results        results;

	struct vl53lb_hap_device_calibration    cal;
};

#ifdef __cplusplus
}
#endif

#endif
