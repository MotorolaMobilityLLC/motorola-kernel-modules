/*******************************************************************************
* @file    vl53lb_hip_xtalk_histogram.c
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
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_xtalk_hist_errors.h"
#include "vl53lb_hip_xtalk_hist_version.h"
#include "vl53lb_hip_xtalk_hist_internal.h"
#include "vl53lb_hip_xtalk_histogram.h"

int32_t vl53lb_hip_xtalk_histogram_get_version(
	struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HIP_XTALK_HIST_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_HIP_XTALK_HIST__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_XTALK_HIST__VERSION__MINOR;
	pversion->build = VL53LB_HIP_XTALK_HIST__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_XTALK_HIST__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_xtalk_histogram_clear(
	struct  vl53lb_hap_hist_data    *pip_hist,
	struct  vl53lb_hap_hist_data    *pxtalk_hist)
{

	int32_t   status = VL53LB_HIP_XTALK_HIST_NO_ERROR;

	if (pip_hist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__CLEAR,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (pxtalk_hist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__CLEAR,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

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

	return status;
}

int32_t vl53lb_hip_xtalk_histogram_main(
	struct  vl53lb_hap_algo_input                *pdevice,
	struct  vl53lb_hap_hist_data                 *pip_hist,
	struct  vl53lb_hap_xtalk_shape_data          *pshape,
	struct  vl53lb_hip_xtalk_hist_algo           *palgo,
	struct  vl53lb_hap_hist_data                 *pxtalk_hist)
{

	int32_t   status = VL53LB_HIP_XTALK_HIST_NO_ERROR;
	int32_t   i = 0;

	uint32_t  cal_select    = 0U;
	int32_t   cal_offset_mm = 0;
	uint32_t  xtalk_shape_bin_data = 0U;
	uint32_t  xtalk_bin_events     = 0U;

	struct  vl53lb_hap_device_results      *presults = NULL;
	struct  vl53lb_hap_device_cfg          *pcfg = NULL;
	struct  vl53lb_hap_calibration_offset  *pcal = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (pip_hist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pshape == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	if (pxtalk_hist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)5);
		return status;
	}

	presults = &(pdevice->results);
	pcfg     = &(pdevice->cfg);
	pcal     = &(pdevice->cal.cal_offset);

	cal_select = (uint32_t)pdevice->results.cfg_meta.cal_select;

	if (cal_select >= VL53LB_DEF__CAL_OFFSET__DATA_SETS) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_CAL_SELECT,
			(uint8_t)6);
		return status;
	}

	cal_offset_mm = (int32_t)pcal->median_range_mm[cal_select];

	if ((presults->rng_xtalk.xtalk_rate_fractional_bits < 12U) ||
		(presults->rng_xtalk.xtalk_rate_fractional_bits > 20U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HIP_XTALK_HIST_ERROR_XTALK_FRAC_BITS_INVALID,
			(uint8_t)8);
		return status;
	}

	status =
		vl53lb_hip_xtalk_histogram_clear(
			pip_hist,
			pxtalk_hist);

	if (status != VL53LB_HIP_XTALK_HIST_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_histogram_clear() failed\n");
		return status;
	}

	if ((pip_hist->channel.hist__type != VL53LB_HIST_TYPE__RTN_ARRAY) ||
			(pcfg->hist_pipe_cfg.xtalk_corr_mode.mode_en == 0U)) {
		VL53LB_HAP_LOGD(
			"Not return histogram or xtalk corr disabled - clearing xtalk histogram\n");
		return status;
	}

	if (pshape->shape_bin_width_mm == 0) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID,
			VL53LB_HIP_XTALK_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_ERROR_BIN_WIDTH_MM_IS_ZERO,
			(uint8_t)7);
		return status;
	}

	vl53lb_hip_xtalk_hist_applied_rate(
		&(pdevice->results.hist_meta),
		&(pip_hist->channel),
		&(pcfg->hist_pipe_cfg),
		&(pcfg->xtalk_rate),
		&(pdevice->results.rng_xtalk),
		&(palgo->xtalk_rate));

	vl53lb_hip_xtalk_hist_median_phase(
		presults->ref_target.range.median_phase,
		pshape->shape_bin_width_mm,
		cal_offset_mm,
		&(palgo->xtalk_phase));

	for (i = 0; i < (int32_t)VL53LB_DEF__SHAPE_MAX_BINS; i++) {

		xtalk_shape_bin_data =
			vl53lb_hip_xtalk_hist_widen_and_shift(
				i,
				palgo->xtalk_phase.xtalk_median_phase,
				pshape,
				&(pcfg->hist_pipe_cfg),
				&(palgo->xtalk_widen));

		xtalk_bin_events =
			VL53LB_MUL_32X32_32(
				palgo->xtalk_rate.xtalk_events_per_bin,
				xtalk_shape_bin_data,
				VL53LB_DEF__HIP_XTALK_SHAPE_VALUE_FRAC_BITS);

		if (xtalk_bin_events > VL53LB_DEF__HIP_HIST_BIN_EVENTS__MAX) {
			xtalk_bin_events = VL53LB_DEF__HIP_HIST_BIN_EVENTS__MAX;
			VL53LB_HAP_LOGD(
				"Xtalk bin events clipped to max at bin %d\n",
				i);
		}

		pxtalk_hist->events.hist__bin_events[i] = xtalk_bin_events;
	}

	return status;
}
