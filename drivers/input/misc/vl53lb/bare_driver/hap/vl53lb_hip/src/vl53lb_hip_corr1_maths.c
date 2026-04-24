/*******************************************************************************
* @file    vl53lb_hip_corr1_maths.c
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

#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"

#include "vl53lb_hip_corr1_maths.h"

uint32_t vl53lb_hip_corr1_calc_bin_sigma(
	uint32_t  corr_hist,
	uint32_t  corr_xtalk,
	uint32_t  corr_snr_wrap_safety_events)
{

	uint32_t sigma_sq = 0U;
	uint32_t sigma    = 0U;

	sigma_sq  = corr_hist + corr_xtalk;
	sigma_sq += corr_snr_wrap_safety_events;

	sigma = VL53LB_INTEGER_SQRT(sigma_sq);

	return sigma;
}

uint32_t vl53lb_hip_corr1_calc_bin_snr(
	uint32_t  corr_hist,
	uint32_t  corr_amb,
	uint32_t  corr_sigma)
{

	uint32_t signal = 0U;
	uint32_t snr    = 0U;

	if (corr_hist > corr_amb) {

		signal = corr_hist - corr_amb;

		snr = vl53lb_hip_maths_div_32d32_32(
				signal,
				corr_sigma,
				VL53LB_DEF__HIP_SNR__FRAC_BITS,
				VL53LB_DEF__HIP_SNR__MAX);
	}

	return snr;
}

uint32_t vl53lb_hip_corr1_calc_edge_snr(
	uint32_t                            min_amb_events_per_bin,
	uint32_t                            amb_events_per_bin_frac,
	uint32_t                            hist_bin_events0,
	uint32_t                            hist_bin_events1,
	uint32_t                            xtalk_bin_events0,
	uint32_t                            xtalk_bin_events1,
	struct  vl53lb_hip_edge1_snr_data  *pdata,
	struct  vl53lb_hip_edge1_snr_op    *pop)
{

	uint32_t noise_sq    = 0U;
	uint32_t noise       = 0U;
	uint32_t signal_diff = 0U;

	pdata->amb_events_per_bin_frac_clipped = amb_events_per_bin_frac;
	pop->edge_snr_amb_clip_warning = 0U;

	if (pdata->amb_events_per_bin_frac_clipped < min_amb_events_per_bin) {
		pdata->amb_events_per_bin_frac_clipped = min_amb_events_per_bin;
		VL53LB_HAP_LOGD(
			"Edge SNR amb clipped to min\n");
	}
	if (pdata->amb_events_per_bin_frac_clipped >
		VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX_AMB_EVENTS) {
		pdata->amb_events_per_bin_frac_clipped =
			VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX_AMB_EVENTS;
		pop->edge_snr_amb_clip_warning = 1U;
	}

	pdata->xtalk_bin_events_sum_clipped =
		xtalk_bin_events1 + xtalk_bin_events0;
	pop->edge_snr_xtalk_clip_warning = 0U;

	if (pdata->xtalk_bin_events_sum_clipped >
	    VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX_XTALK_EVENTS) {
		pdata->xtalk_bin_events_sum_clipped =
			VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX_XTALK_EVENTS;
		pop->edge_snr_xtalk_clip_warning = 1U;
	}

	noise_sq = (pdata->xtalk_bin_events_sum_clipped << 8U);
	noise_sq += (pdata->amb_events_per_bin_frac_clipped << 5U);

	noise = VL53LB_INTEGER_SQRT(noise_sq);

	signal_diff = 0;
	if (hist_bin_events1 > hist_bin_events0) {
		signal_diff = hist_bin_events1 - hist_bin_events0;
		VL53LB_HAP_LOGD(
			"Edge SNR sig diff %u\n", signal_diff);
	}
	if (signal_diff > VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX_SIG_EVENTS) {
		signal_diff = VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX_SIG_EVENTS;
		VL53LB_HAP_LOGD(
			"Edge SNR sig diff clipped\n");
	}

	signal_diff <<= 8U;

	pop->edge_snr_value = 0U;
	if (noise > 0) {
		pop->edge_snr_value =
			VL53LB_DIV_32D32_32(signal_diff, noise);
		VL53LB_HAP_LOGD(
			"Edge SNR value %u\n", pop->edge_snr_value);
	}

	if (pop->edge_snr_value > VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX) {
		pop->edge_snr_value =
			VL53LB_DEF__HIP_EDGE_CONFIDENCE__MAX;
		VL53LB_HAP_LOGD(
			"Edge SNR value clipped\n");
	}

	return pop->edge_snr_value;
}

uint32_t vl53lb_hip_corr1_calc_edge_phase(
	uint32_t  bin,
	uint32_t  amb_events_per_bin_frac,
	uint32_t  hist_bin_events0,
	uint32_t  hist_bin_events1)
{

	uint32_t amb = amb_events_per_bin_frac << 1U;
	uint32_t signal_diff = 0U;
	uint32_t signal_sum  = 0U;
	uint32_t phase_frac  = 0U;
	uint32_t phase       = 0U;

	signal_sum = (hist_bin_events1 + hist_bin_events0);
	signal_sum <<= VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__FRAC_BITS;

	signal_sum = (signal_sum > amb) ? (signal_sum - amb) : 0U;

	signal_diff = 0U;
	if (hist_bin_events1 > hist_bin_events0) {
		signal_diff = hist_bin_events1;
		signal_diff -= hist_bin_events0;
	}

	phase_frac =
		vl53lb_hip_maths_div_32d32_32(
			signal_diff,
			signal_sum,
			(VL53LB_DEF__HIP_PHASE__FRAC_BITS +
			VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__FRAC_BITS),
			VL53LB_DEF__HIP_PHASE__MAX);

	phase = (bin << VL53LB_DEF__HIP_PHASE__FRAC_BITS) + phase_frac;

	return phase;
}

uint32_t vl53lb_hip_corr1_calc_gradient_snr(
	uint32_t  corr_hist0,
	uint32_t  corr_hist1,
	uint32_t  corr_snr_wrap_safety_events)
{

	uint32_t gradient = 0U;
	uint32_t sigma_sq = 0U;
	uint32_t sigma    = 0U;
	uint32_t snr      = 0U;

	gradient = (corr_hist1 > corr_hist0) ? (corr_hist1 - corr_hist0) : 0U;
	sigma_sq = corr_hist1 + corr_hist0 + corr_snr_wrap_safety_events;
	sigma    = VL53LB_INTEGER_SQRT(sigma_sq);

	if ((gradient > 0U) && (sigma > 0U)) {

		snr =
			vl53lb_hip_maths_div_32d32_32(
				gradient,
				sigma,
				VL53LB_DEF__HIP_SNR__FRAC_BITS,
				VL53LB_DEF__HIP_SNR__MAX);
	}

	return snr;
}

uint32_t vl53lb_hip_corr1_shape_linear_interp(
	int32_t   xd,
	int32_t   y0,
	int32_t   y1,
	int32_t   ym)
{

	int32_t  interp_y = y1 - y0;
	int32_t  interp_mult =
		VL53LB_MULS_32X32_32(xd, interp_y, VL53LB_DEF__HIP_PHASE__FRAC_BITS);
	int32_t  interp_value = y0 + interp_mult;

	interp_value = (interp_value > ym) ? ym : interp_value;
	interp_value = (interp_value < 0) ? 0 : interp_value;

	return (uint32_t)interp_value;
}
