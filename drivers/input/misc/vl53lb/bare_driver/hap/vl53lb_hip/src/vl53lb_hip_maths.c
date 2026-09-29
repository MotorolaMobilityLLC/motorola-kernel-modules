/*******************************************************************************
* @file    vl53lb_hip_maths.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_errors.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths_errors.h"
#include "vl53lb_hip_maths_version.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_hip_maths_get_version(
	struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HIP_MATHS_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIP_MATHS_LAYER_ID,
			(uint8_t)VL53LB_HIP_MATHS_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_HIP_MATHS_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_MATHS_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_MATHS_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_MATHS_DEF__VERSION__REVISION;

	return status;
}

uint32_t vl53lb_hip_maths_div_32d32_32(
	uint32_t  dividend,
	uint32_t  divisor,
	uint32_t  req_up_shift,
	uint32_t  max_value)
{

	uint32_t  up_shift    = 0U;
	uint32_t  dn_shift    = 0U;
	uint32_t  up_dividend = 0U;
	uint32_t  dn_divisor  = 0U;
	uint32_t  value      = 0U;

	if (req_up_shift >= 32U) {
		VL53LB_HAP_LOGD(
			"Invalid requested up shift: %u, returning zero\n",
			req_up_shift);
		return 0U;
	}

	up_shift = vl53lb_maths_leading_zero_count(dividend);
	if (up_shift > req_up_shift) {
		up_shift = req_up_shift;
		VL53LB_HAP_LOGD("Limited up shift to %u\n", up_shift);
	}
	dn_shift = req_up_shift - up_shift;

	up_dividend = dividend << up_shift;
	dn_divisor = divisor >> dn_shift;

	if (up_dividend > 0U && dn_divisor > 0U) {
		value = VL53LB_DIV_32D32_32(up_dividend, dn_divisor);

		if (value > max_value) {
			value = max_value;
			VL53LB_HAP_LOGD("Limited value to %u\n", value);
		}
	}

	return value;
}

uint32_t vl53lb_hip_maths_effective_bins_per_pclk(
	uint32_t histo_bin_width)
{

	uint32_t effective_bins_per_pclk = 8U >> (histo_bin_width & 0x03);

	return effective_bins_per_pclk;
}

uint32_t vl53lb_hip_maths_vcsel_shot_avg_applied(
	uint32_t tactive,
	uint32_t histo_bin_width,
	uint32_t tblank,
	uint32_t tdither_max)
{

	uint32_t tactive_pclks = (tactive + 1U) << (histo_bin_width & 0x03);
	uint32_t vcsel_shot_avg_applied = 0U;

	vcsel_shot_avg_applied = (tactive_pclks + tblank) << 1U;

	vcsel_shot_avg_applied += tdither_max;

	return vcsel_shot_avg_applied;
}

uint32_t vl53lb_hip_maths_amb_events_per_bin_scaler(
	uint32_t    vcsel_shot_avg_applied,
	uint32_t    ranging_window_mult,
	uint32_t    effective_bins_per_pclk)
{

	uint32_t  numerator = 0U;
	uint32_t  denominator =
		vcsel_shot_avg_applied * effective_bins_per_pclk;
	uint32_t  scaler = 0U;

	if ((ranging_window_mult < 11U) && (denominator > 0U)) {
		numerator = 1U << (20U + 1U + ranging_window_mult);
		scaler = VL53LB_DIV_32D32_32(numerator, denominator);
		VL53LB_HAP_LOGD("Calculated scaler: %u\n", scaler);
	}
	return scaler;
}

uint32_t vl53lb_hip_maths_amb_events_per_bin_frac(
	uint32_t    ambient_window_events,
	uint32_t    amb_events_per_bin_scaler)
{

	uint32_t events_per_bin_frac =	VL53LB_MUL_32X32_32(
			ambient_window_events, amb_events_per_bin_scaler, 16U);

	if (events_per_bin_frac > VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__MAX) {
		events_per_bin_frac = VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__MAX;
		VL53LB_HAP_LOGD("Clipped events_per_bin_frac to %u\n",
				(uint32_t)events_per_bin_frac);
	}

	return events_per_bin_frac;
}

uint32_t vl53lb_hip_maths_amb_events_per_bin_int(
	uint32_t    events_per_bin_frac)
{

	uint32_t events_per_bin_int = events_per_bin_frac +
		(VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__UNITY >> 1U);

	events_per_bin_int >>= VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__FRAC_BITS;

	return events_per_bin_int;
}

uint32_t vl53lb_hip_maths_amb_variance_per_bin(
	uint32_t  hist_ambient_counter,
	uint32_t  amb_events_per_bin_scaler,
	uint32_t  frac_bits)
{

	uint32_t amb_scaler_sq = 0U;
	uint32_t amb_variance_per_bin = 0U;
	uint32_t dn_shift = 0U;

	if (frac_bits > 20U) {
		VL53LB_HAP_LOGD(
			"Invalid frac_bits: %u\n", frac_bits);
		return 0U;
	}

	amb_scaler_sq =
		vl53lb_maths_mult_32x32_32(
			amb_events_per_bin_scaler,
			amb_events_per_bin_scaler,
			16U);

	dn_shift = 24U - frac_bits;

	amb_variance_per_bin =
		vl53lb_maths_mult_32x32_32(
			hist_ambient_counter,
			amb_scaler_sq,
			dn_shift);

	return amb_variance_per_bin;
}

uint32_t vl53lb_hip_maths_rate_mcps_24bit(
	uint32_t      events,
	uint32_t      duration_us,
	uint32_t      frac_bits)
{

	uint32_t rate_mcps = 0U;
	uint32_t up_shift = 0U;

	if ((frac_bits < 21U) && (duration_us > 0U)) {
		up_shift = 5U + frac_bits;
		rate_mcps =
			vl53lb_hip_maths_div_32d32_32(
				events,
				duration_us,
				up_shift,
				VL53LB_DEF__HIP_24B_RATE_MCPS__MAX);
	}

	return rate_mcps;
}

uint32_t vl53lb_hip_maths_rate_mcps_30bit(
	uint32_t  events,
	uint32_t  duration_us,
	uint32_t  frac_bits)
{

	uint64_t rate_mcps = 0U;
	uint32_t up_shift = 0U;

	if ((frac_bits < 21U) && (duration_us > 0U)) {
		up_shift = 5U + frac_bits;
		rate_mcps = (uint64_t)events << (uint64_t)up_shift;
		rate_mcps =
			VL53LB_DIVS_64D64_64(
				rate_mcps,
				(uint64_t)duration_us);
	}

	if (rate_mcps > (uint64_t)VL53LB_DEF__HIP_30B_RATE_MCPS__MAX) {
		rate_mcps = (uint64_t)VL53LB_DEF__HIP_30B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Clipped rate_mcps to %u\n", (uint32_t)rate_mcps);
	}

	return (uint32_t)rate_mcps;
}

uint32_t vl53lb_hip_maths_rate_mcps_per_spad(
	uint32_t  rate_mcps,
	uint32_t  effective_spad_count)
{

	uint64_t rate_mcps_per_spad = 0U;

	if (effective_spad_count > 0U) {
		rate_mcps_per_spad = (uint64_t)rate_mcps << (uint64_t)8U;
		rate_mcps_per_spad =
			VL53LB_DIVS_64D64_64(
				rate_mcps_per_spad,
				(uint64_t)effective_spad_count);
	}

	if (rate_mcps_per_spad >
			(uint64_t)VL53LB_DEF__HIP_RATE_MCPS_PER_SPAD__MAX) {
		rate_mcps_per_spad =
			(uint64_t)VL53LB_DEF__HIP_RATE_MCPS_PER_SPAD__MAX;
		VL53LB_HAP_LOGD(
			"Clipped rate_mcps_per_spad to %u\n",
			(uint32_t)rate_mcps_per_spad);
	}

	return (uint32_t)rate_mcps_per_spad;
}

uint32_t vl53lb_hip_maths_median_phase(
	int32_t                         filta0,
	int32_t                         filta1,
	uint32_t                        median_bin)
{

	uint32_t numerator   = vl53lb_maths_abs_value(filta0);
	uint32_t denominator = vl53lb_maths_abs_value(filta1) + numerator;
	uint32_t phase       = 0U;

	phase =
		vl53lb_hip_maths_div_32d32_32(
			numerator,
			denominator,
			VL53LB_DEF__HIP_PHASE__FRAC_BITS,
			VL53LB_DEF__HIP_PHASE__MAX);

	phase += (median_bin << VL53LB_DEF__HIP_PHASE__FRAC_BITS);

	return phase;
}

int32_t vl53lb_hip_maths_range_mm(
	uint32_t    ref_phase,
	uint32_t    rtn_phase,
	int16_t     offset_mm,
	uint16_t    bin_width_mm,
	uint16_t    gain_corr_factor,
	uint8_t     range_ctrl_offset_corr_en,
	uint8_t     range_ctrl_clip_en)
{

	uint32_t range_phase = 0U;
	uint32_t range_mag   = 0;
	uint32_t range_neg   = 1;
	int32_t  range_mm    = 0;

	if (rtn_phase < ref_phase) {
		range_phase = ref_phase - rtn_phase;
		range_neg = 1;
	} else {
		range_phase = rtn_phase - ref_phase;
		range_neg = 0;
	}

	range_mag =
		VL53LB_MUL_32X32_32(
			range_phase,
			(uint32_t)bin_width_mm,
			17);

	range_mm = (range_neg > 0) ? -(int32_t)range_mag : (int32_t)range_mag;

	if (range_ctrl_offset_corr_en  == 1U) {
		range_mm += (int32_t)offset_mm;
		VL53LB_HAP_LOGD(
			"Applied offset correction of %d mm\n", offset_mm);
	}

	range_mag = (range_mm < 0) ? (uint32_t)(-range_mm) : (uint32_t)range_mm;
	range_neg = (range_mm < 0) ? 1U : 0U;

	range_mag =
		VL53LB_MUL_32X32_32(
			range_mag,
			(uint32_t)gain_corr_factor,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	range_mm = (range_neg > 0) ? -(int32_t)range_mag : (int32_t)range_mag;

	if (range_mm > (int32_t)VL53LB_DEF__HIP_RANGE_MM__MAX) {
		range_mm = (int32_t)VL53LB_DEF__HIP_RANGE_MM__MAX;
		VL53LB_HAP_LOGD(
			"Clipped range_mm to max of %d mm\n",
			(int32_t)VL53LB_DEF__HIP_RANGE_MM__MAX);
	}
	if (range_mm < (int32_t)VL53LB_DEF__HIP_RANGE_MM__MIN) {
		range_mm = (int32_t)VL53LB_DEF__HIP_RANGE_MM__MIN;
		VL53LB_HAP_LOGD(
			"Clipped range_mm to min of %d mm\n",
			(int32_t)VL53LB_DEF__HIP_RANGE_MM__MIN);
	}

	if ((range_ctrl_clip_en > 0) && (range_mm < 0)) {
		range_mm = 0;
		VL53LB_HAP_LOGD(
			"Clipped range_mm to 0 mm due to negative value\n");
	}

	return range_mm;
}

uint32_t vl53lb_hip_maths_shape_linear_interp(
	int32_t   xd,
	int32_t   y0,
	int32_t   y1)
{

	int32_t  interp_y = y1 - y0;
	int32_t  interp_mult = VL53LB_MULS_32X32_32(
				xd, interp_y, VL53LB_DEF__HIP_PHASE__FRAC_BITS);
	int32_t  interp_value = y0 + interp_mult;

	if (interp_value > (int32_t)VL53LB_DEF__HIP_XTALK_SHAPE_VALUE_MAX) {
		interp_value = (int32_t)VL53LB_DEF__HIP_XTALK_SHAPE_VALUE_MAX;
		VL53LB_HAP_LOGD(
			"Clipped interp_value to max of %u\n",
			(uint32_t)interp_value);
	}
	if (interp_value < 0) {
		interp_value = 0;
		VL53LB_HAP_LOGD(
			"Clipped interp_value to min of 0\n");
	}

	return (uint32_t)interp_value;
}

int32_t vl53lb_hip_maths_hist_amb_bin_events(
	struct  vl53lb_hap_hist_meta_data  *pmeta,
	struct  vl53lb_hap_hist_data       *pdata)
{

	int32_t  status = VL53LB_HIP_MATHS_NO_ERROR;
	struct   vl53lb_hap_hist_bin_events  *pevents = NULL;
	struct   vl53lb_hap_amb_bin_events   *pamb    = NULL;

	if (pmeta == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_MATHS_LAYER_ID,
			VL53LB_HIP_MATHS_FUNC_ID__HIST_AMB_BIN_EVENTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		 return status;
	}

	if (pdata == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_MATHS_LAYER_ID,
			VL53LB_HIP_MATHS_FUNC_ID__HIST_AMB_BIN_EVENTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	pevents = &(pdata->events);
	pamb    = &(pdata->amb);

	if (pmeta->amb_events_per_bin_scaler == 0U) {
		status = vl53lb_hap_error_handler(
				VL53LB_HIP_MATHS_LAYER_ID,
				VL53LB_HIP_MATHS_FUNC_ID__HIST_AMB_BIN_EVENTS,
				(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
				(uint8_t)3);
		return status;
	}

	pamb->amb_events_per_bin_frac =
		vl53lb_hip_maths_amb_events_per_bin_frac(
			pevents->hist__amb_window_events,
			pmeta->amb_events_per_bin_scaler);

	pamb->amb_events_per_bin_int =
		vl53lb_hip_maths_amb_events_per_bin_int(
			pamb->amb_events_per_bin_frac);

	return status;
}
