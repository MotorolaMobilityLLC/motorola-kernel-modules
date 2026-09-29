/*******************************************************************************
* @file    vl53lb_hip2_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_platform_log.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"

#include "vl53lb_hip2_defs.h"
#include "vl53lb_hip2_luts.h"
#include "vl53lb_hip2_errors.h"
#include "vl53lb_hip2_internal.h"

int32_t vl53lb_hip2_check_input(
	uint8_t                             func_id,
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_hip2_algo           *palgo,
	struct  vl53lb_hip2_work           *pwork)
{
	int32_t status = VL53LB_HAP_NO_ERR;

	struct  vl53lb_hap_hist_meta_data  *phist_meta = NULL;
	struct  vl53lb_hap_hist_data       *prtn_hist = NULL;
	struct  vl53lb_hap_hist_data       *pref_hist = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	phist_meta = &(pdevice->results.hist_meta);

	if (phist_meta->bin_width_mm < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)4);
		return status;
	}

	if (phist_meta->bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)5);
		return status;
	}

	if (phist_meta->amb_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)6);
		return status;
	}

	if (phist_meta->pk_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)7);
		return status;
	}

	if (phist_meta->amb_events_per_bin_scaler < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)8);
		return status;
	}

	prtn_hist = &(pdevice->results.rtn_hist);

	if (prtn_hist->channel.hist__effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)9);
		return status;
	}

	pref_hist = &(pdevice->results.ref_hist);

	if (pref_hist->channel.hist__effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)10);
		return status;
	}

	return status;
}

void vl53lb_hip2_clear_rng_xtalk_data(
	uint32_t                          init_adaptive_en,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *pdata)
{

	pdata->xtalk_monitor_mcps_per_spad        = 0U;
	pdata->xtalk_monitor_mcps_per_spad_sigma  = 0U;
	pdata->xtalk_monitor_mcps_per_spad_scaled = 0U;
	pdata->xtalk_monitor_location        = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pdata->xtalk_monitor_status          = 0;
	pdata->xtalk_monitor_change_flag     = 0U;

	if (init_adaptive_en > 0U) {
		pdata->xtalk_adaptive_mcps_per_spad = (uint32_t)pcal->mcps_per_spad_default;
		VL53LB_HAP_LOGD(
			"vl53lb_hip2_clear_rng_xtalk_data() init adaptive xtalk\n");
	}

	pdata->xtalk_adaptive_use_default   = 1U;
	pdata->xtalk_applied_mcps_per_spad  = 0U;
	pdata->xtalk_rate_fractional_bits   = (uint32_t)pcal->mcps_frac_bits;
}

void vl53lb_hip2_clear_xtalk_hist_data(
	struct  vl53lb_hap_hist_data    *pip_hist,
	struct  vl53lb_hap_hist_data    *pxtalk_hist)
{

	memset(
		pxtalk_hist,
		0U,
		sizeof(struct vl53lb_hap_hist_data));

	memcpy(
		&(pxtalk_hist->channel),

		&(pip_hist->channel),

		sizeof(struct vl53lb_hap_hist_channel_data));

	pxtalk_hist->channel.hist__no_of_bins = VL53LB_DEF__HIP_HIST_MAX_BINS;
	pxtalk_hist->channel.hist__type  = VL53LB_HIST_TYPE__XTALK;
}

void vl53lb_hip2_clear_rng_channel_data(
	struct  vl53lb_hap_rng_channel_data *pchan)
{

	memset(pchan, 0U, sizeof(struct vl53lb_hap_rng_channel_data));
}

void vl53lb_hip2_clear_rng_target_data(
	struct  vl53lb_hap_rng_target_data *ptgt)
{

	memset(ptgt, 0U, sizeof(struct vl53lb_hap_rng_target_data));

	ptgt->corr.peak_location =
		(int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	ptgt->range.median_bin =
		(int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
}

void vl53lb_hip2_ambient_rate(
	struct  vl53lb_hap_hist_data         *phist,
	struct  vl53lb_hap_hist_meta_data    *pmeta,
	struct  vl53lb_hap_rng_common_data   *pcommon,
	struct  vl53lb_hap_rng_channel_data  *pchannel)
{

	uint32_t rate_mcps = 0U;

	rate_mcps =
		vl53lb_hip_maths_rate_mcps_24bit(
			phist->events.hist__amb_window_events,
			pmeta->amb_duration_us,
			pcommon->rate_fractional_bits);

	pchannel->amb_rate_mcps_per_spad =
		vl53lb_hip_maths_rate_mcps_per_spad(
			rate_mcps,
			pchannel->effective_spad_count);
}

void vl53lb_hip2_peak_rate_calc_rate_scaler(
	struct  vl53lb_hap_hist_pipe_cfg       *pcfg,
	struct  vl53lb_hap_hist_channel_data   *pchannel,
	struct  vl53lb_hip2_rate_data          *pdata)
{

	pdata->rate_temperature_delta = (int32_t)pchannel->hist__silicon_temp_degc;
	pdata->rate_temperature_delta -= (int32_t)pcfg->rate_temp_corr_degc;

	pdata->rate_temperature_mult   = 0;
	pdata->rate_temperature_scaler = VL53LB_DEF__HIP_SCALE_FACTOR_UNITY;
	pdata->rate_overall_scaler     = (uint32_t)pcfg->rate_gain_corr_factor;

	if (pcfg->rate_ctrl_temp_comp_en > 0U) {

		pdata->rate_temperature_mult =
			VL53LB_MULS_32X32_32(
				pdata->rate_temperature_delta,
				(int32_t)pcfg->rate_temp_gain_corr_factor,
				0);

		pdata->rate_temperature_scaler += pdata->rate_temperature_mult;

		if (pdata->rate_temperature_scaler < 0) {
			pdata->rate_temperature_scaler = 0;
			VL53LB_HAP_LOGD("Rate temperature scaler below 0, clamped to 0\n");
		}
		if (pdata->rate_temperature_scaler > (int32_t)VL53LB_DEF__HIP_SCALE_FACTOR_MAX) {
			pdata->rate_temperature_scaler = (int32_t)VL53LB_DEF__HIP_SCALE_FACTOR_MAX;
			VL53LB_HAP_LOGD("Rate temperature scaler above max, clamped to max\n");
		}

		pdata->rate_overall_scaler =
			VL53LB_MUL_32X32_32(
				(uint32_t)pdata->rate_temperature_scaler,
				(uint32_t)pcfg->rate_gain_corr_factor,
				VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

		if (pdata->rate_overall_scaler > VL53LB_DEF__HIP_SCALE_FACTOR_MAX) {
			pdata->rate_overall_scaler = VL53LB_DEF__HIP_SCALE_FACTOR_MAX;
			VL53LB_HAP_LOGD("Rate overall scaler above max, clamped to max\n");
		}
	}
}

void vl53lb_hip2_peak_rate(
	struct  vl53lb_hap_hist_data          *phist,
	struct  vl53lb_hap_hist_meta_data     *pmeta,
	struct  vl53lb_hap_hist_pipe_cfg      *pcfg,
	struct  vl53lb_hap_rng_common_data    *pcommon,
	struct  vl53lb_hip2_rate_data         *pdata,
	struct  vl53lb_hap_rng_target_data    *ptgt)
{

	uint32_t rate_mcps = 0U;
	uint32_t rate_mcps_per_spad = 0U;
	struct  vl53lb_hap_hist_channel_data *pchannel = &(phist->channel);

	vl53lb_hip2_peak_rate_calc_rate_scaler(
		pcfg,
		pchannel,
		pdata);

	pdata->rate_mcps_uncomp =
		vl53lb_hip_maths_rate_mcps_24bit(
			ptgt->events.sig_events,
			pmeta->pk_duration_us,
			(uint32_t)pcommon->rate_fractional_bits);

	rate_mcps_per_spad =
		vl53lb_hip_maths_rate_mcps_per_spad(
			pdata->rate_mcps_uncomp,
			(uint32_t)pchannel->hist__effective_spad_count);

	if (rate_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_per_spad = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD("Rate MCPS per SPAD above max, clamped to max\n");
	}

	pdata->rate_mcps_per_spad_uncomp = rate_mcps_per_spad;

	rate_mcps =
		VL53LB_MUL_32X32_32(
			(uint32_t)pdata->rate_mcps_uncomp,
			(uint32_t)pdata->rate_overall_scaler,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	if (rate_mcps > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD("Rate MCPS above max, clamped to max\n");
	}

	rate_mcps_per_spad =
		vl53lb_hip_maths_rate_mcps_per_spad(
			rate_mcps,
			(uint32_t)pchannel->hist__effective_spad_count);

	if (rate_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_per_spad = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD("Rate MCPS per SPAD above max, clamped to max\n");
	}

	ptgt->rate_uncomp.peak_rate_mcps_per_spad_uncomp =
		pdata->rate_mcps_per_spad_uncomp;
	ptgt->range.peak_rate_mcps_per_spad = rate_mcps_per_spad;
}

void vl53lb_hip2_median_range(
	uint32_t                              hist__type,
	int16_t                               cal_offset_mm,
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hap_hist_meta_data    *pmeta,
	struct  vl53lb_hap_rng_target_data   *pref_target,
	struct  vl53lb_hap_rng_target_data   *prtn_target)
{

	prtn_target->range.median_range_mm = 0;

	if (hist__type == VL53LB_HIST_TYPE__RTN_ARRAY) {
		prtn_target->range.median_range_mm =
			vl53lb_hip_maths_range_mm(
				pref_target->range.median_phase,
				prtn_target->range.median_phase,
				cal_offset_mm,
				pmeta->bin_width_mm,
				pcfg->range_gain_corr_factor,
				pcfg->range_ctrl.range_offset_corr_en,
				0U);

	}
}

uint32_t vl53lb_hip2_target_checker(
	struct  vl53lb_hip2_checker_cfg       *pcfg,
	struct  vl53lb_hap_target_range_data  *prng)
{

	uint32_t  distance_valid = 0U;
	uint32_t  thresh_valid = 0U;
	uint32_t  is_valid = 0U;
	uint32_t  value  = 0U;
	uint32_t  thresh = 0U;

	if ((prng->median_range_mm >= pcfg->distance_thresh_min) &&
	    (prng->median_range_mm <= pcfg->distance_thresh_max)) {
		distance_valid = 1U;
	}

	switch (pcfg->type) {
	case VL53LB_HIP2_CHECKER_TYPE__SNR:
		value  = prng->median_range_snr;
		thresh = pcfg->snr_thresh;
		break;
	case VL53LB_HIP2_CHECKER_TYPE__REFLECTANCE:
		value  = prng->target_reflectance_pc;
		thresh = pcfg->reflectance_pc_thresh;
		break;
	default:
		value  = prng->peak_rate_mcps_per_spad;
		thresh = pcfg->rate_mcps_per_spad_thresh;
		break;
	}

	if (pcfg->mode == VL53LB_HIP2_CHECKER_MODE__LESS_THAN) {
		thresh_valid = (value < thresh) ? 1U : 0U;
		VL53LB_HAP_LOGD("Less than checker mode");
	} else {
		thresh_valid = (value > thresh) ? 1U : 0U;
		VL53LB_HAP_LOGD("Greater than checker mode");
	}

	if (distance_valid && thresh_valid) {
		is_valid = 1U;
		prng->target_status = pcfg->target_status;
	}

	return is_valid;
}

void vl53lb_hip2_target_status(
	struct  vl53lb_hip2_checkers_cfg     *pcfg,
	struct  vl53lb_hap_hist_data         *phist,
	struct  vl53lb_hap_rng_target_data   *ptarget)
{

	int32_t i = 0;

	if (phist->channel.hist__stream_count > 0U) {
		ptarget->range.target_status = VL53LB_TARGET_STATUS__VALID;
		VL53LB_HAP_LOGD("Target status set to VALID\n");
	} else {
		ptarget->range.target_status = VL53LB_TARGET_STATUS__VALID_1ST_RNG;
		VL53LB_HAP_LOGD("Target status set to VALID_1ST_RNG\n");
	}

	for (i = 0;
		(i < pcfg->no_of_checkers) && (i < VL53LB_DEF__HIP2_MAX_TARGET_CHECKERS);
		 i++) {
		(void)vl53lb_hip2_target_checker(
			&(pcfg->data[i]),
		    &(ptarget->range));
		if (ptarget->range.target_status == VL53LB_TARGET_STATUS__VALID_PILE_UP) {
			VL53LB_HAP_LOGD(
				"Target status set to VALID_PILE_UP, skipping subsequent checkers\n");
			break;
		}
	}
}
