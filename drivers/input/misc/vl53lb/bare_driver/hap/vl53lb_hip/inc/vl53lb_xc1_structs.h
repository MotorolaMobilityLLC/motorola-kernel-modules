/*******************************************************************************
* @file    vl53lb_xc1_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
*
*******************************************************************************/

#ifndef __VL53LB_XC1_STRUCTS_H__
#define __VL53LB_XC1_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_xc1_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_xc1_error_t {

	uint8_t    algo_id;

	uint8_t    algo_func_id;

	uint8_t    algo_error_code;

	uint8_t    algo_error_value;
};

struct vl53lb_xc1_ip_t {

	int16_t    cal__distance_mm;

	uint16_t   cal__reflectance_pc;
};

struct vl53lb_xc1_cfg_t {

	uint32_t   cfg__mode;

	uint32_t   cfg__min_valid_stream_count;

	int16_t    cfg__tol_median_range_mm;

	uint32_t   cfg__min_valid_cal_samples;

	uint32_t   cfg__min_valid_mon_samples;

	uint32_t   cfg__rate_window_end_offset;

	uint32_t   cfg__rate_fractional_bits;

	uint32_t   cfg__rate_scaler;

	uint32_t   cfg__rate_margin_mcps_per_spad;

	uint32_t   cfg__rate_max_mcps_per_spad;

	uint32_t   cfg__rate_min_mcps_per_spad;

	uint32_t   cfg__leaky_windows_mm[VL53LB_DEF__XC1_SHAPE_WINDOWS_SIZE];

	uint32_t   cfg__shape_lut_size;

	uint32_t   cfg__shape_median_bin;
};

struct vl53lb_xc1_mon_samples_t {

	uint32_t   cal_select;

	uint32_t   no_of_samples;

	uint32_t   xtalk_mon_fractional_bits;

	uint32_t   xtalk_mon_mcps_per_spad[VL53LB_DEF__XC1_MAX_SAMPLES];
};

struct vl53lb_xc1_timing_t {

	uint32_t   effective_bins_per_pclk;

	uint32_t   tactive_pclks;

	uint32_t   hist_no_of_bins;

	uint32_t   cal_select;

	uint32_t   bin_width_mm;

	uint32_t   bin_duration_us;

	uint32_t   amb_events_per_bin_scaler;
};

struct vl53lb_xc1_window_t {

	uint32_t   xtalk_median_bin;

	uint32_t   xtalk_rate_window_end;

	uint32_t   xtalk_leaky0_window_bins[VL53LB_DEF__XC1_SHAPE_WINDOWS_SIZE];

	uint32_t   xtalk_leaky1_window_bins[VL53LB_DEF__XC1_SHAPE_WINDOWS_SIZE];
};

struct vl53lb_xc1_range_sums_t {

	int32_t    silicon_temp_degc_start;

	int32_t    silicon_temp_degc_end;

	int32_t    rtn_median_range_mm;

	uint32_t   rtn_median_range_snr;

	uint32_t   rtn_effective_spad_count;

	uint32_t   rtn_rate_fractional_bits;

	uint32_t   ref_peak_rate_mcps_per_spad;

	uint32_t   ref_effective_spad_count;

	uint32_t   rtn_median_phase;

	uint32_t   ref_median_phase;
};

struct vl53lb_xc1_hist_sums_t {

	uint64_t   rtn_ambient_counter;

	uint32_t   rtn_hist_bin[VL53LB_DEF__RTN_HIST_MAX_BINS];
};

struct vl53lb_xc1_status_t {

	uint32_t   cal_status;

	uint32_t   rng_status;

	uint32_t   call_count;

	uint32_t   valid_sample_count;

	uint32_t   rng_snr;

	int32_t    rng_mm;
};

struct vl53lb_xc1_range_avg_t {

	int32_t    silicon_temp_degc_start;

	int32_t    silicon_temp_degc_end;

	int32_t    rtn_median_range_mm;

	uint32_t   rtn_median_range_snr;

	uint32_t   rtn_effective_spad_count;

	uint32_t   rtn_rate_fractional_bits;

	uint32_t   ref_peak_rate_mcps_per_spad;

	uint32_t   ref_effective_spad_count;

	uint32_t   rtn_median_phase;

	uint32_t   ref_median_phase;
};

struct vl53lb_xc1_hist_avg_t {

	uint32_t   hist_no_of_bins;

	uint32_t   bin_width_mm;

	uint32_t   median_phase;

	uint32_t   rtn_ambient_counter;

	uint32_t   rtn_amb_events_per_bin;

	uint32_t   rtn_hist_bin[VL53LB_DEF__RTN_HIST_MAX_BINS];
};

struct vl53lb_xc1_phase_shift_t {

	int32_t    op_median_phase;

	int32_t    phase_shift;

	int32_t    phase_shift_bin;

	int32_t    phase_shift_frac;
};

struct vl53lb_xc1_rate_events_t {

	uint32_t   xtalk_max_bin_idx;

	uint32_t   xtalk_rng_events;

	uint32_t   xtalk_sig_events;
};

struct vl53lb_xc1_rate_char_t {

	uint32_t   cal_select;

	uint32_t   xtalk_rate_mcps;

	uint32_t   xtalk_rate_mcps_per_spad;

	uint32_t   xtalk_rate_fractional_bits;

	int32_t    xtalk_silicon_temp_degc_start;

	int32_t    xtalk_silicon_temp_degc_end;
};

struct vl53lb_xc1_mon_char_t {

	uint32_t   cal_select;

	uint32_t   no_of_samples;

	uint32_t   xtalk_mon_mcps_per_spad_min;

	uint32_t   xtalk_mon_mcps_per_spad_mean;

	uint32_t   xtalk_mon_mcps_per_spad_max;

	uint32_t   xtalk_mon_mcps_per_spad_stddev;

	uint32_t   xtalk_mon_fractional_bits;
};

struct vl53lb_xc1_shape_char_t {

	uint32_t   shape_no_of_bins;

	uint32_t   shape_bin_width_mm;

	uint32_t   shape_median_phase;

	uint32_t   shape_bin_data[VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS];
};

struct vl53lb_xc1_shape_log_t {

	uint32_t   shape_no_of_bins;

	uint32_t   shape_bin_width_mm;

	uint32_t   shape_median_phase;

	int32_t    shape_bin_data[VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS];
};

struct vl53lb_xc1_linreg_data_t {

	int32_t    n;

	int32_t    sum_x;

	int32_t    sum_x2;

	int32_t    sum_xy;

	int32_t    sum_y;

	int32_t    denom;
};

struct vl53lb_xc1_linreg_op_t {

	int32_t    fit_m;

	int32_t    fit_c;
};

#ifdef __cplusplus
}
#endif

#endif
