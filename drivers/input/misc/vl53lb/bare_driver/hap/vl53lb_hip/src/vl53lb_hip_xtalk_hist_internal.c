/*******************************************************************************
* @file    vl53lb_hip_xtalk_hist_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xtalk_hist_internal.h"

void vl53lb_hip_xtalk_hist_adaptive_rate(
	struct  vl53lb_hap_hist_pipe_cfg             *pcfg,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *prate)
{

	prate->xtalk_adaptive_mcps_per_spad = 0U;
	prate->xtalk_adaptive_use_default   = 1U;

	if ((prate->xtalk_monitor_location !=
		VL53LB_DEF__HIP_INVALID_BIN_LOCATION) &&
		(pcfg->xtalk_corr_mode.src_select ==
			VL53LB_HIP_XTALK_CORR_SRC_SEL__ADAPTIVE)) {

		prate->xtalk_adaptive_mcps_per_spad =
			VL53LB_MUL_32X32_32(
				prate->xtalk_monitor_mcps_per_spad,
				(uint32_t)pcfg->xtalk_adaptive_scaler,
				12U);

		prate->xtalk_adaptive_use_default = 0U;

		if (prate->xtalk_adaptive_mcps_per_spad <
						pcal->mcps_per_spad_min) {
			prate->xtalk_adaptive_use_default = 1U;
			VL53LB_HAP_LOGD(
				"Xtalk adaptive rate below min\n");
		}
		if (prate->xtalk_adaptive_mcps_per_spad >
						pcal->mcps_per_spad_max) {
			prate->xtalk_adaptive_use_default = 1U;
			VL53LB_HAP_LOGD(
				"Xtalk adaptive rate above max\n");
		}

		if (prate->xtalk_adaptive_use_default == 0U) {
			prate->xtalk_adaptive_mcps_per_spad =
				VL53LB_MUL_32X32_32(
					prate->xtalk_adaptive_mcps_per_spad,
					(uint32_t)pcfg->xtalk_margin_scaler,
					12U);
			VL53LB_HAP_LOGD(
				"Xtalk adaptive rate used: %u Mcps/SPAD\n",
				prate->xtalk_adaptive_mcps_per_spad);
		}
	}
}

uint32_t vl53lb_hip_xtalk_hist_events_per_bin(
	uint16_t  effective_spad_count,
	uint32_t  bin_duration_us,
	uint32_t  rate_mcps_per_spad,
	uint32_t  rate_fractional_bits)
{

	uint32_t  xtalk_events_per_bin = 0U;
	uint32_t  tmp32u0 = 0U;
	uint32_t  tmp32u1 = 0U;

	tmp32u0 =
		VL53LB_MUL_32X32_32(
			(uint32_t)effective_spad_count,
			(uint32_t)bin_duration_us,
			2U);

	tmp32u1 = 11U + (uint32_t)rate_fractional_bits;
	xtalk_events_per_bin =
		VL53LB_MUL_32X32_32(
			tmp32u0,
			rate_mcps_per_spad,
			tmp32u1);

	if (xtalk_events_per_bin > VL53LB_DEF__HIP_HIST_BIN_EVENTS__MAX) {
		xtalk_events_per_bin = VL53LB_DEF__HIP_HIST_BIN_EVENTS__MAX;
		VL53LB_HAP_LOGD(
			"Xtalk events per bin clipped at max\n");
	}

	return xtalk_events_per_bin;
}

void vl53lb_hip_xtalk_hist_applied_rate(
	struct  vl53lb_hap_hist_meta_data            *pmeta,
	struct  vl53lb_hap_hist_channel_data         *pchannel,
	struct  vl53lb_hap_hist_pipe_cfg             *pcfg,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *prate,
	struct  vl53lb_hip_xtalk_hist_rate_data      *pdata)
{

	pdata->xtalk_rate_temperature_delta =
		(int32_t)pchannel->hist__silicon_temp_degc;
	pdata->xtalk_rate_temperature_delta -=
		(int32_t)pcal->silicon_temp_degc;
	pdata->xtalk_rate_temperature_mult = 0;
	pdata->xtalk_rate_temperature_scaler =
		(int32_t)VL53LB_DEF__HIP_SCALE_FACTOR_UNITY;

	if (pcfg->xtalk_corr_mode.temp_comp_en > 0U) {

		pdata->xtalk_rate_temperature_mult =
			VL53LB_MULS_32X32_32(
				pdata->xtalk_rate_temperature_delta,
				(int32_t)pcfg->xtalk_corr_temp_gain_factor,
				0);

		pdata->xtalk_rate_temperature_scaler +=
			pdata->xtalk_rate_temperature_mult;

		if (pdata->xtalk_rate_temperature_scaler < 0) {
			pdata->xtalk_rate_temperature_scaler = 0;
			VL53LB_HAP_LOGD(
				"Xtalk rate temp scaler clipped at min\n");
		}
		if (pdata->xtalk_rate_temperature_scaler >
				(int32_t)VL53LB_DEF__HIP_SCALE_FACTOR_MAX) {
			pdata->xtalk_rate_temperature_scaler =
				(int32_t)VL53LB_DEF__HIP_SCALE_FACTOR_MAX;
			VL53LB_HAP_LOGD(
				"Xtalk rate temp scaler clipped at max\n");
		}
	}

	if ((pcfg->xtalk_corr_mode.src_select ==
			VL53LB_HIP_XTALK_CORR_SRC_SEL__DEFAULT) ||
				(prate->xtalk_adaptive_use_default > 0U)) {

		pdata->xtalk_applied_mcps_per_spad = pcal->mcps_per_spad_default;
		if (pcfg->xtalk_corr_mode.temp_comp_en > 0U) {
			pdata->xtalk_applied_mcps_per_spad =
				VL53LB_MUL_32X32_32(
					pcal->mcps_per_spad_default,
					(uint32_t)pdata->xtalk_rate_temperature_scaler,
					VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);
			VL53LB_HAP_LOGD(
				"Xtalk default rate used: %u Mcps/SPAD\n",
				pdata->xtalk_applied_mcps_per_spad);
		}

	} else {
		pdata->xtalk_applied_mcps_per_spad =
			prate->xtalk_adaptive_mcps_per_spad;
		VL53LB_HAP_LOGD(
			"Xtalk adaptive rate used: %u Mcps/SPAD\n",
			pdata->xtalk_applied_mcps_per_spad);
	}

	pdata->xtalk_events_per_bin =
		vl53lb_hip_xtalk_hist_events_per_bin(
			pchannel->hist__effective_spad_count,
			pmeta->bin_duration_us,
			pdata->xtalk_applied_mcps_per_spad,
			prate->xtalk_rate_fractional_bits);

	prate->xtalk_applied_mcps_per_spad = pdata->xtalk_applied_mcps_per_spad;
}

void vl53lb_hip_xtalk_hist_median_phase(
	uint32_t                                   ref_median_phase,
	uint32_t                                   bin_width_mm,
	int32_t                                    cal_offset_median_range_mm,
	struct  vl53lb_hip_xtalk_hist_phase_data  *pdata)
{

	uint32_t tmp32u0 = 0U;

	if (cal_offset_median_range_mm < 0) {
		pdata->xtalk_offset_mag = (uint32_t)-cal_offset_median_range_mm;
		pdata->xtalk_offset_neg = 1U;
	} else {
		pdata->xtalk_offset_mag = (uint32_t)cal_offset_median_range_mm;
		pdata->xtalk_offset_neg = 0U;
	}

	tmp32u0 = pdata->xtalk_offset_mag << 17U;
	pdata->xtalk_offset_phase =
		VL53LB_DIV_32D32_32(
			tmp32u0,
			(uint32_t)bin_width_mm);

	if (pdata->xtalk_offset_neg > 0U) {
		tmp32u0 = ref_median_phase + pdata->xtalk_offset_phase;
		VL53LB_HAP_LOGD(
			"median phase calc: ref %u + offset %u = %u\n",
			ref_median_phase,
			pdata->xtalk_offset_phase,
			tmp32u0);
	} else {
		if (ref_median_phase > pdata->xtalk_offset_phase) {
			tmp32u0 = ref_median_phase - pdata->xtalk_offset_phase;
			VL53LB_HAP_LOGD(
				"median phase calc: ref %u - offset %u = %u\n",
				ref_median_phase,
				pdata->xtalk_offset_phase,
				tmp32u0);
		} else {
			tmp32u0 = 0U;
			VL53LB_HAP_LOGD(
				"median phase calc: ref %u - offset %u < 0, clip to 0\n",
				ref_median_phase,
				pdata->xtalk_offset_phase);
		}
	}

	if (tmp32u0 > (uint32_t)VL53LB_DEF__HIP_PHASE__MAX) {
		tmp32u0 = (uint32_t)VL53LB_DEF__HIP_PHASE__MAX;
		VL53LB_HAP_LOGD(
			"median phase clipped at max\n");
	}

	pdata->xtalk_median_phase = tmp32u0;
}

uint32_t vl53lb_hip_xtalk_hist_interp_location(
	int32_t                                    xtalk_bin_idx,
	uint32_t                                   xtalk_median_phase,
	uint32_t                                   shape_median_phase,
	struct  vl53lb_hap_hist_pipe_cfg          *pcfg,
	struct  vl53lb_hip_xtalk_hist_widen_data  *pdata)
{

	uint32_t  widen = 0U;

	pdata->xtalk_median_phase_adjusted = 0U;
	if (xtalk_median_phase > (uint32_t)VL53LB_DEF__HIP_PHASE__ROUND) {
		pdata->xtalk_median_phase_adjusted =
					xtalk_median_phase -
					(uint32_t)VL53LB_DEF__HIP_PHASE__ROUND;
		VL53LB_HAP_LOGD(
			"xtalk median phase adjusted: %u\n",
			pdata->xtalk_median_phase_adjusted);
	}

	pdata->xtalk_bin_phase =
		(uint32_t)xtalk_bin_idx << VL53LB_DEF__HIP_PHASE__FRAC_BITS;

	widen = (uint32_t)pcfg->xtalk_shape_widen_left << 4U;
	if (pdata->xtalk_bin_phase < pdata->xtalk_median_phase_adjusted) {
		pdata->xtalk_bin_phase += widen;
		if (pdata->xtalk_bin_phase >
				pdata->xtalk_median_phase_adjusted) {
			pdata->xtalk_bin_phase =
				pdata->xtalk_median_phase_adjusted;
			VL53LB_HAP_LOGD(
				"xtalk bin phase clipped at median phase\n");
		}
		VL53LB_HAP_LOGD(
			"xtalk bin phase after left widen: %u\n",
			pdata->xtalk_bin_phase);
	}

	widen = (uint32_t)pcfg->xtalk_shape_widen_right << 4U;
	if (pdata->xtalk_bin_phase > pdata->xtalk_median_phase_adjusted) {
		if (pdata->xtalk_bin_phase > widen) {
			pdata->xtalk_bin_phase -= widen;
			VL53LB_HAP_LOGD(
				"xtalk bin phase after right widen: %u\n",
				pdata->xtalk_bin_phase);
		} else {
			pdata->xtalk_bin_phase = 0U;
			VL53LB_HAP_LOGD(
				"xtalk bin phase after right widen clipped at 0\n");
		}
		if (pdata->xtalk_bin_phase < pdata->xtalk_median_phase_adjusted) {
			pdata->xtalk_bin_phase =
				pdata->xtalk_median_phase_adjusted;
			VL53LB_HAP_LOGD(
				"xtalk bin phase clipped at median phase\n");
		}
		VL53LB_HAP_LOGD(
			"xtalk bin phase after right widen: %u\n",
			pdata->xtalk_bin_phase);
	}

	pdata->shape_median_phase =
		shape_median_phase >> VL53LB_DEF__HIP_PHASE__FRAC_BITS;
	pdata->shape_median_phase <<= VL53LB_DEF__HIP_PHASE__FRAC_BITS;

	if (pdata->shape_median_phase < pdata->xtalk_median_phase_adjusted) {

		pdata->phase_offset = pdata->xtalk_median_phase_adjusted;
		pdata->phase_offset -= pdata->shape_median_phase;

		pdata->shape_bin_phase = 0U;
		if (pdata->xtalk_bin_phase > pdata->phase_offset) {
			pdata->shape_bin_phase = pdata->xtalk_bin_phase;
			pdata->shape_bin_phase -= pdata->phase_offset;
		}

	} else {

		pdata->phase_offset = pdata->shape_median_phase;
		pdata->phase_offset -= pdata->xtalk_median_phase_adjusted;

		pdata->shape_bin_phase = pdata->xtalk_bin_phase;
		pdata->shape_bin_phase += pdata->phase_offset;
	}

	pdata->shape_bin_idx =
		pdata->shape_bin_phase >> VL53LB_DEF__HIP_PHASE__FRAC_BITS;
	pdata->shape_frac_phase  = pdata->shape_bin_phase;
	pdata->shape_frac_phase -=
		(pdata->shape_bin_idx << VL53LB_DEF__HIP_PHASE__FRAC_BITS);

	return pdata->shape_bin_idx;
}

uint32_t vl53lb_hip_xtalk_hist_widen_and_shift(
	int32_t                                    xtalk_bin_idx,
	uint32_t                                   xtalk_median_phase,
	struct  vl53lb_hap_xtalk_shape_data       *pshape,
	struct  vl53lb_hap_hist_pipe_cfg          *pcfg,
	struct  vl53lb_hip_xtalk_hist_widen_data  *pdata)
{

	uint32_t  xtalk_shape_bin_data = 0U;
	uint32_t  idx = 0U;

	idx =
		vl53lb_hip_xtalk_hist_interp_location(
			xtalk_bin_idx,
			xtalk_median_phase,
			pshape->shape_median_phase,
			pcfg,
			pdata);

	if (idx >= (VL53LB_DEF__SHAPE_MAX_BINS - 1U)) {

		idx = VL53LB_DEF__SHAPE_MAX_BINS - 1U;
		xtalk_shape_bin_data = pshape->shape_bin_data[idx];

	} else {

		xtalk_shape_bin_data =
			vl53lb_hip_maths_shape_linear_interp(
				(int32_t)pdata->shape_frac_phase,
				(int32_t)pshape->shape_bin_data[idx],
				(int32_t)pshape->shape_bin_data[idx + 1U]);
		VL53LB_HAP_LOGD(
			"shape bin %d interp: frac %u, bin0 %u, bin1 %u, out %u\n",
			xtalk_bin_idx,
			pdata->shape_frac_phase,
			pshape->shape_bin_data[idx],
			pshape->shape_bin_data[idx + 1U],
			xtalk_shape_bin_data);

	}

	return xtalk_shape_bin_data;
}
