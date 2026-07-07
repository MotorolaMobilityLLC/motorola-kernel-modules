/*******************************************************************************
* @file    vl53lb_hap_common_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HAP_COMMON_STRUCTS_H__
#define __VL53LB_HAP_COMMON_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_unions.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_version {

	uint32_t   major;

	uint32_t   minor;

	uint32_t   build;

	uint32_t   revision;
};

struct vl53lb_hap_calibration_offset {

	int16_t    distance_mm;

	uint16_t   reflectance_pc;

	uint16_t   effective_spad_count[VL53LB_DEF__CAL_OFFSET__DATA_SETS];

	int16_t    median_range_mm[VL53LB_DEF__CAL_OFFSET__DATA_SETS];

	int16_t    min_range_mm[VL53LB_DEF__CAL_OFFSET__DATA_SETS];

	uint32_t   rate_mcps_per_spad[VL53LB_DEF__CAL_OFFSET__DATA_SETS];

	uint8_t    rate_fractional_bits[VL53LB_DEF__CAL_OFFSET__DATA_SETS];

	int8_t     silicon_temp_degc[VL53LB_DEF__CAL_OFFSET__DATA_SETS];
};

struct vl53lb_hap_calibration_dss {

	uint8_t    spad__aperture_rtn;

	uint8_t    dss_max_dark_effective_spads;

	uint16_t   dss_max_light_effective_spads;
};

struct vl53lb_hap_mcu_debug {

	union vl53lb_hap_mcu_debug_modes_u debug_modes;

	uint16_t   breakpoint_enables;

	union vl53lb_hap_mcu_logger_enable_u logger_enable;

	uint8_t    debug;

	uint8_t    debug_manual_spads;

	uint8_t    fw_no_otp_cp;

	uint8_t    avg_temp_sel;

	uint8_t    full_crc_checksum_code;
};

struct vl53lb_hap_ana_delays {

	uint8_t    delays_avdd1v1_por;

	uint8_t    delays_pll_en;

	uint8_t    delays_pll_lock;

	uint8_t    delays_cp_en;

	uint8_t    delays_cp_rstn_overload;

	uint8_t    delays_continuity_ext;

	uint8_t    delays_wd_ext;

	uint8_t    vcsel_sel_ion;
};

struct vl53lb_hap_rdout {

	union vl53lb_hap_rdout_enables_u enables;

	uint16_t   afe_en_rtn;

	uint8_t    afe_en_ref;
};

struct vl53lb_hap_phase_cfg {

	uint8_t    phase_rotation_increment_period;
};

struct vl53lb_hap_vcsel_timing {

	uint8_t    tactive;

	uint8_t    tblank;

	uint8_t    tblank_offset;

	uint8_t    tdither_max;

	uint8_t    histo_bin_width;

	uint8_t    tamb_deadtime;

	uint16_t   ambient_window;

	uint8_t    ranging_window_multiple;

	uint8_t    hist_start_position;

	uint8_t    pulse_width;
};

struct vl53lb_hap_cp_collapse {

	uint8_t    retry;

	uint8_t    mode;

	union vl53lb_hap_force_min_spads_u force_min_spads;
};

struct vl53lb_hap_sequencing_enables {

	union vl53lb_hap_sequencing_enables_u enables;
};

struct vl53lb_hap_hist_pipe_cfg {

	union vl53lb_hap_hist_mode_u hist_mode;

	uint8_t    hist_start_bin_ref;

	uint8_t    hist_start_bin_rtn;

	uint8_t    hist_end_bin_ref;

	uint8_t    hist_end_bin_rtn;

	int16_t    xtalk_corr_temp_gain_factor;

	union vl53lb_hap_hist_xtalk_corr_mode_u xtalk_corr_mode;

	uint16_t   xtalk_adaptive_scaler;

	uint16_t   xtalk_margin_scaler;

	uint8_t    xtalk_adaptive_start_bin;

	uint8_t    xtalk_adaptive_end_bin;

	union vl53lb_adaptive_xtalk_lower_u xtalk_adaptive_lower;

	union vl53lb_adaptive_xtalk_upper_u xtalk_adaptive_upper;

	uint8_t    xtalk_adaptive_edge_offset;

	uint8_t    xtalk_shape_widen_left;

	uint8_t    xtalk_shape_widen_right;

	uint16_t   corr_snr_wrap_safety_events;

	uint16_t   corr_snr_thresh;

	uint16_t   corr_edge_thresh_min_ambient;

	uint16_t   corr_edge_thresh_confidence;

	uint8_t    corr_closest_tgt_max_window;

	uint8_t    corr_closest_edge_max_window;

	uint16_t   corr_filter_coeffs_data[VL53LB_DEF__CORR_FILTER_COEFFS_SIZE];

	uint8_t    corr_filter_coeffs_size;

	union vl53lb_hist_pipe_pw_hist_search_start_u pw_hist_search_start;

	union vl53lb_hist_pipe_pw_hist_search_end_u pw_hist_search_end;

	union vl53lb_hist_pipe_pw_hist_window_start_u pw_hist_window_start;

	union vl53lb_hist_pipe_pw_hist_window_end_u pw_hist_window_end;

	uint8_t    pw_hist_filter_half_width;

	int8_t     rate_pulse_width_corr;

	uint16_t   rate_temp_gain_corr_factor;

	int8_t     rate_temp_corr_degc;

	uint16_t   rate_gain_corr_factor;

	uint8_t    rate_fractional_bits;

	uint8_t    rate_ctrl_temp_comp_en;

	uint16_t   range_gain_corr_factor;
	union vl53lb_hap_hist_range_ctrl_u range_ctrl;
};

struct vl53lb_hap_hist_pipe_cal_xtalk_rate {

	uint32_t   mcps_per_spad_max;

	uint32_t   mcps_per_spad_min;

	uint32_t   mcps_per_spad_default;

	uint8_t    mcps_frac_bits;

	int8_t     silicon_temp_degc;
};

struct vl53lb_hap_hist_pipe_cal_xtalk_shape {

	uint8_t    lut_data[VL53LB_DEF__SHAPE_LUT_SIZE];

	uint16_t   leaky_init[VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE];

	uint8_t    leaky_coeff[VL53LB_DEF__SHAPE_LEAKY_COEFF_SIZE];

	uint8_t    lut_size;

	uint8_t    lut_median_bin;
};

struct vl53lb_hap_sequencing_options {

	uint8_t    options;
};

struct vl53lb_hap_vhv {

	uint8_t    temp_gradient;

	uint8_t    excess_bias;
};

struct vl53lb_hap_ref_threshold {

	uint8_t    low_rate_thresh_mcps;

	uint8_t    high_rate_thresh_mcps;
};

struct vl53lb_hap_dss {

	uint8_t    dss_mode;

	uint16_t   tgt_rate_upper_thresh_mcps;

	uint16_t   tgt_rate_lower_thresh_mcps;

	uint16_t   init_spads_mpx;

	uint16_t   min_spads_mpx;

	uint16_t   max_spads_mpx;

	uint16_t   manual_mpx_en;

	uint8_t    min_disable;

	uint8_t    max_enable;

	uint8_t    prog_lut_non_aperture[VL53LB_DEF__PROG_LUT_NON_APERTURE_SIZE];

	uint8_t    prog_lut_aperture[VL53LB_DEF__PROG_LUT_APERTURE_SIZE];
};

struct vl53lb_hap_phasecal {

	uint8_t    update_ctrl;

	uint16_t   tgt_phase;
};

struct vl53lb_hap_notification {

	uint8_t    mode;
};

struct vl53lb_hap_threshold {

	union vl53lb_hap_threshold_mode_u mode;

	uint16_t   distance_upper;

	uint16_t   distance_lower;

	uint32_t   pk_rate_upper;

	uint32_t   pk_rate_lower;

	uint16_t   snr_confidence_threshold;
};

struct vl53lb_hap_timing {

	uint8_t    cal_select;

	uint8_t    req_spread_spectrum_pc;

	uint16_t   req_frame_rate;

	uint32_t   req_tint;
};

struct vl53lb_hap_ui_mode {

	uint8_t    range_mode;

	uint8_t    report_mode;

	union vl53lb_hap_result_packet_enables_u result_packet_enables;

	union vl53lb_hap_sram_raw_u sram_raw_hist_copy_en;
};

struct vl53lb_hap_req_pll_freq {

	uint16_t   req_pll_freq_mhz;
};

struct vl53lb_hap_htol {

	union vl53lb_hap_htol_config_u htol_config;
};

struct vl53lb_hap_ref_hist_crc {

	uint8_t    histo_ref_crc;
};

struct vl53lb_hap_rtn_hist_crc {

	uint8_t    histo_rtn_crc;
};

struct vl53lb_hap_calibration_defect_map {

	uint16_t   rtn_mpx[VL53LB_DEF__RTN_DEFECT_MPX_SIZE];

	uint8_t    rtn_1x_good_spad_count;

	uint8_t    rtn_5x_good_spad_count;
};

struct vl53lb_hap_hist_channel_data {

	uint16_t   hist__effective_spad_count;

	uint8_t    hist__stream_count;

	int8_t     hist__silicon_temp_degc;

	uint8_t    hist__no_of_bins;

	uint8_t    hist__zone_id;

	uint8_t    hist__type;
};

struct vl53lb_hap_hist_bin_events {

	uint32_t   hist__amb_window_events;

	uint32_t   hist__bin_events[VL53LB_DEF__HIP_HIST_MAX_BINS];
};

struct vl53lb_hap_amb_bin_events {

	uint32_t   amb_events_per_bin_frac;

	uint32_t   amb_events_per_bin_int;
};

struct vl53lb_hap_xtalk_shape_data {

	uint32_t   shape_no_of_bins;

	uint32_t   shape_bin_width_mm;

	uint32_t   shape_median_phase;

	uint32_t   shape_bin_data[VL53LB_DEF__SHAPE_MAX_BINS];
};

struct vl53lb_hap_cfg_meta_data {

	uint32_t   distance_mode;

	uint32_t   cal_select;
};

struct vl53lb_hap_hist_meta_data {

	uint16_t   bin_width_mm;

	uint32_t   bin_duration_us;

	uint32_t   amb_duration_us;

	uint32_t   rng_duration_us;

	uint32_t   pk_duration_us;

	uint32_t   amb_events_per_bin_scaler;

	uint8_t    histo_meta_data_crc;
};

struct vl53lb_hap_rng_meta_data {

	union vl53lb_hap_rng_meta_data_status_u status;

	uint8_t    error_code;

	uint8_t    warn_code;

	uint8_t    stream_count;

	uint32_t   time_stamp_start;

	uint32_t   time_stamp_end;

	uint16_t   time_stamp_freq;

	int8_t     silicon_temperature_degc_start;

	int8_t     silicon_temperature_degc_end;

	uint8_t    rng_meta_data_crc;
};

struct vl53lb_hap_xmon_edge_data {

	int32_t    edge_location;

	int32_t    edge_status;

	uint32_t   edge_snr;
};

struct vl53lb_hap_xmon_window_data {

	int32_t    state;

	uint32_t   thresh_events;

	uint32_t   thresh_snr;

	int32_t    is_bin_valid;

	int32_t    start_bin;

	int32_t    end_bin;

	int32_t    width_bins;

	int32_t    peak_location;

	uint32_t   peak_events;

	uint32_t   peak_snr;

	int32_t    xmon_location;

	uint32_t   xmon_events;

	uint32_t   xmon_snr;
};

struct vl53lb_hap_xmon_phase_data {

	uint32_t   start_phase;

	uint32_t   end_phase;

	uint32_t   width_phase;
};

struct vl53lb_hap_xmon_events_data {

	uint32_t   xtalk_monitor_events;

	uint32_t   xtalk_monitor_sigma;
};

struct vl53lb_hap_xmon_stats_data {

	uint32_t   xtalk_stats_mcps_per_spad_mean;

	uint32_t   xtalk_stats_mcps_per_spad_sigma;

	uint32_t   xtalk_stats_samples;

	uint32_t   xtalk_stats_change_confidence;
};

struct vl53lb_hap_rng_xtalk_data {

	uint32_t   xtalk_monitor_mcps_per_spad;

	uint32_t   xtalk_monitor_mcps_per_spad_sigma;

	uint32_t   xtalk_monitor_mcps_per_spad_scaled;

	int32_t    xtalk_monitor_location;

	int32_t    xtalk_monitor_status;

	uint32_t   xtalk_monitor_change_flag;

	uint32_t   xtalk_adaptive_mcps_per_spad;

	uint32_t   xtalk_adaptive_use_default;

	uint32_t   xtalk_applied_mcps_per_spad;

	uint32_t   xtalk_rate_fractional_bits;
};

struct vl53lb_hap_rng_common_data {

	uint32_t   rate_fractional_bits;
};

struct vl53lb_hap_rng_channel_data {

	uint32_t   amb_rate_mcps_per_spad;

	uint16_t   effective_spad_count;

	uint32_t   rng__zone_id;
};

struct vl53lb_hap_target_edge_data {

	int32_t    start_bin;

	int32_t    end_bin;

	int32_t    max_bin;

	int32_t    edge_location;

	uint32_t   edge_snr;

	uint32_t   edge_phase;
};

struct vl53lb_hap_rng_edge_data {

	int32_t    min_range_location;

	uint32_t   min_range_phase;

	uint32_t   min_range_snr;

	int32_t    min_range_mm;
};

struct vl53lb_hap_target_corr_data {

	uint32_t   xtalk_corr;

	int32_t    peak_location;

	uint32_t   peak_corr;

	uint32_t   peak_sigma;

	uint32_t   peak_snr;

	uint32_t   peak_status;
};

struct vl53lb_hap_target_window_data {
	int32_t    window_start;
	int32_t    window_end;
	int32_t    search_start;
	int32_t    search_end;
};

struct vl53lb_hap_target_events_data {
	uint32_t   amb_events;
	uint32_t   rng_events;
	uint32_t   sig_events;
	uint32_t   xtalk_events;
};

struct vl53lb_hap_target_rate_data {

	uint32_t   peak_rate_mcps_per_spad_uncomp;
};

struct vl53lb_hap_target_range_data {

	uint32_t   peak_rate_mcps_per_spad;

	int32_t    median_bin;

	uint32_t   median_phase;

	uint32_t   median_range_snr;

	uint32_t   median_sigma_mm;

	int32_t    median_range_mm;

	uint32_t   target_reflectance_pc;

	uint32_t   target_status;
};

struct vl53lb_hap_rng_target_data {

	struct vl53lb_hap_target_corr_data corr;

	struct vl53lb_hap_target_events_data events;

	struct vl53lb_hap_target_rate_data rate_uncomp;

	struct vl53lb_hap_target_range_data range;
};

struct vl53lb_hap_rng_targets_data {

	uint32_t   max_targets;

	uint32_t   no_of_targets;

	uint32_t   median_range_src;

	struct vl53lb_hap_rng_target_data targets[VL53LB_DEF__MAX_TARGETS_PER_ZONE];
};

struct vl53lb_hap_phase_data {

	uint32_t   rtn_median_phase;

	uint32_t   rtn_min_phase;

	uint32_t   ref_median_phase;

	uint32_t   ref_min_phase;

	uint8_t    phase__crc;
};

struct vl53lb_hap_corr_data {

	int32_t    no_of_bins;

	int32_t    peak_location;

	uint32_t   peak_corr;

	uint32_t   amb;

	uint32_t   data[VL53LB_DEF__HIP_HIST_MAX_BINS];
};

#ifdef __cplusplus
}
#endif

#endif
