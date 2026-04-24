/*******************************************************************************
* @file    vl53lb_td_structs.h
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

#ifndef __VL53LB_TD_STRUCTS_H__
#define __VL53LB_TD_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_maths_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_td_cfg_t {

	uint32_t   td_max_zero_phase;

	uint32_t   td_noise_sigma_multiplier;

	uint32_t   td_amb_correction_factor;

	uint32_t   td_snr_safety_margin_factor;

	uint32_t   td_wrap_reflectance_pc;
};

struct vl53lb_td_ffp_t {
	struct vl53lb_maths_ffp_u32_t tmp0;
	struct vl53lb_maths_ffp_u32_t tmp1;
	struct vl53lb_maths_ffp_u32_t tmp2;
	struct vl53lb_maths_ffp_u32_t tmp3;
};

struct vl53lb_td_timing_t {

	uint32_t   effective_bins_per_pclk;

	uint32_t   tactive_pclks;

	uint32_t   hist_no_of_bins;

	uint32_t   vcsel_pulse_width_bins;

	uint32_t   vcsel_timing__ranging_window;

	uint32_t   macro_period_vclks;

	uint32_t   macro_period_duty_cycle;

	uint32_t   pll_period_us;

	uint32_t   bin_width_us;

	uint32_t   bin_width_mm;
};

struct vl53lb_td_distance_t {

	uint32_t   wrap_around_phase;

	uint32_t   wrap_around_distance_mm;
};

struct vl53lb_td_int_t {
	uint32_t   cal_rate_dist_ratio;
	uint32_t   cal_rate_dist_ratio_sq;
	uint32_t   cal_rate_reflect_ratio;
	uint32_t   cal_rate_scaler;
	struct vl53lb_maths_ffp_u32_t sig_events_scaler;
	struct vl53lb_maths_ffp_u32_t cal_rate_mcps_per_spad;
};

struct vl53lb_td_events_t {
	struct vl53lb_maths_ffp_u32_t sig_events;
	struct vl53lb_maths_ffp_u32_t sig_noise;
};

struct vl53lb_td_tmp_t {
	struct vl53lb_maths_ffp_u32_t dither_tmp0;
	struct vl53lb_maths_ffp_u32_t dither_tmp1;
	struct vl53lb_maths_ffp_u32_t dither_tmp2;
	struct vl53lb_maths_ffp_u32_t dither_tmp3;
	struct vl53lb_maths_ffp_u32_t dither_tmp4;
	struct vl53lb_maths_ffp_u32_t dither_tmp5;
};

struct vl53lb_td_op_t {

	uint32_t   no_of_dither_steps;

	uint32_t   vcsel_timing__tdither_max;

	uint32_t   tdither_max_clipped_flag;

	uint32_t   vcsel_shot_avg_period_pclks;

	uint32_t   vcsel_shot_avg_period_us;
};

#ifdef __cplusplus
}
#endif

#endif
