/*******************************************************************************
* @file    vl53lb_hip_xtalk_monitor.c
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

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xmon_errors.h"
#include "vl53lb_hip_xmon_version.h"
#include "vl53lb_hip_xmon_internal.h"
#include "vl53lb_hip_xtalk_monitor.h"

int32_t vl53lb_hip_xtalk_monitor_get_version(
		struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_HIP_XMON_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_XMON_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_XMON_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_XMON_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_xtalk_monitor_set_defaults(
	struct  vl53lb_hip_xmon_algo   *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	status =
		vl53lb_hip_xmon_set_config(
			VL53LB_DISTANCE_MODE__LONG,
			palgo);

	return status;
}

int32_t vl53lb_hip_xtalk_monitor_set_config(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip_xmon_algo   *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	status =
		vl53lb_hip_xmon_set_config(
			pdevice->results.cfg_meta.distance_mode,
			palgo);

	return status;
}

int32_t vl53lb_hip_xtalk_monitor_calc_rate(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_xmon_algo         *palgo,
	struct  vl53lb_hap_hist_data         *phist)
{

	int32_t  status    = VL53LB_HAP_NO_ERR;

	uint32_t  ref_median_bin = 0U;
	int32_t   edge_delta     = 0;
	uint32_t  amb_var        = 0U;
	uint32_t  xtalk_var      = 0U;

	struct  vl53lb_hap_hist_pipe_cfg             *pcfg   = NULL;
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal   = NULL;
	struct  vl53lb_hap_hist_meta_data            *pmeta  = NULL;
	struct  vl53lb_hap_hist_channel_data         *pchan  = NULL;
	struct  vl53lb_hap_xmon_edge_data            *pedge  = NULL;
	struct  vl53lb_hap_rng_xtalk_data            *prates = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (phist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	pcfg  = &(pdevice->cfg.hist_pipe_cfg);
	pcal  = &(pdevice->cfg.xtalk_rate);
	pmeta = &(pdevice->results.hist_meta);
	pchan = &(phist->channel);
	pedge  = &(pdevice->results.xmon_edge);
	prates = &(pdevice->results.rng_xtalk);

	if (pmeta->bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO,
			(uint8_t)4);
		return status;
	}

	if (pchan->hist__effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_ERROR_RTN_EFFECTIVE_SPADS_IS_ZERO,
			(uint8_t)5);
		return status;
	}

	prates->xtalk_monitor_events = 0U;
	prates->xtalk_monitor_sigma = 0U;
	prates->xtalk_monitor_mcps_per_spad = 0U;
	prates->xtalk_monitor_mcps_per_spad_sigma = 0U;
	prates->xtalk_monitor_location = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;

	prates->xtalk_adaptive_mcps_per_spad = 0U;
	prates->xtalk_adaptive_use_default   = 1U;
	prates->xtalk_applied_mcps_per_spad  = pcal->mcps_per_spad_default;
	prates->xtalk_rate_fractional_bits   = pcal->mcps_frac_bits;

	if (pedge->edge_location == VL53LB_DEF__HIP_INVALID_BIN_LOCATION) {
		VL53LB_HAP_LOGD(
			"Xtalk edge location (%d) is invalid\n",
			pedge->edge_location);
		return status;
	}

	ref_median_bin =
		(pdevice->results.ref_target.range.median_phase >> 10U);

	edge_delta =
		pedge->edge_location - (int32_t)ref_median_bin;

	if (edge_delta < (int32_t)pcfg->xtalk_adaptive_lower.valid) {
		VL53LB_HAP_LOGD(
			"Xtalk edge location (%d) < lower valid threshold (%d)\n",
			pedge->edge_location,
			(int32_t)pcfg->xtalk_adaptive_lower.valid);
		return status;
	}
	if (edge_delta > (int32_t)pcfg->xtalk_adaptive_upper.valid) {
		VL53LB_HAP_LOGD(
			"Xtalk edge location (%d) > upper valid threshold (%d)\n",
			pedge->edge_location,
			(int32_t)pcfg->xtalk_adaptive_upper.valid);
		return status;
	}

	prates->xtalk_monitor_location = pedge->edge_location;
	prates->xtalk_monitor_location += (int32_t)pcfg->xtalk_adaptive_edge_offset;

	prates->xtalk_monitor_events =
		phist->events.hist__bin_events[prates->xtalk_monitor_location];

	amb_var =
		vl53lb_hip_maths_amb_variance_per_bin(
			phist->events.hist__amb_window_events,
			pmeta->amb_events_per_bin_scaler,
			0U);

	xtalk_var = amb_var + prates->xtalk_monitor_events;

	prates->xtalk_monitor_sigma = VL53LB_INTEGER_SQRT(xtalk_var);

	 prates->xtalk_monitor_events =
		(prates->xtalk_monitor_events > phist->amb.amb_events_per_bin_int) ?
		(prates->xtalk_monitor_events - phist->amb.amb_events_per_bin_int) : 0U;

	prates->xtalk_monitor_mcps_per_spad =
		vl53lb_hip_xmon_calc_rate_per_spad(
			prates->xtalk_monitor_events,
			pdevice->results.hist_meta.bin_duration_us,
			(uint32_t)pchan->hist__effective_spad_count,
			palgo->cfg.rate_gain_corr_factor,
			prates->xtalk_rate_fractional_bits);

	prates->xtalk_monitor_mcps_per_spad_sigma =
		vl53lb_hip_xmon_calc_rate_per_spad(
			prates->xtalk_monitor_sigma,
			pdevice->results.hist_meta.bin_duration_us,
			(uint32_t)pchan->hist__effective_spad_count,
			palgo->cfg.rate_gain_corr_factor,
			prates->xtalk_rate_fractional_bits);

	return status;
}
