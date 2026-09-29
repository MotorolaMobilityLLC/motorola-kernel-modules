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
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xmon_defs.h"
#include "vl53lb_hip_xmon_errors.h"
#include "vl53lb_hip_xmon_version.h"
#include "vl53lb_hip_xmon_config.h"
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

	vl53lb_hip_xmon_set_defaults(palgo);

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

int32_t vl53lb_hip_xtalk_monitor_start_rng_init(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip_xmon_algo   *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if ((pdevice->cfg.xtalk_rate.mcps_frac_bits < 12U) ||
		(pdevice->cfg.xtalk_rate.mcps_frac_bits > 20U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CAL_PARM,
			(uint8_t)3);
		return status;
	}

	vl53lb_hip_xmon_accum_clear(
		&(palgo->accum));

	vl53lb_hip_xmon_calc_xmon_rate_datum(
		&(pdevice->cfg.xtalk_rate),
		&(pdevice->cfg.hist_pipe_cfg),
		&(palgo->ip));

	return status;
}

int32_t vl53lb_hip_xtalk_monitor_main(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_xmon_algo         *palgo,
	struct  vl53lb_hap_hist_data         *phist)
{

	int32_t  status    = VL53LB_HAP_NO_ERR;
	int32_t  xmon_location = 0;

	uint32_t  amb_var        = 0U;
	uint32_t  xtalk_var      = 0U;

	struct  vl53lb_hap_hist_pipe_cfg             *pcfg    = NULL;
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal    = NULL;
	struct  vl53lb_hap_hist_meta_data            *pmeta   = NULL;
	struct  vl53lb_hap_hist_channel_data         *pchan   = NULL;
	struct  vl53lb_hap_xmon_edge_data            *pedge   = NULL;
	struct  vl53lb_hap_xmon_events_data          *pevents = NULL;
	struct  vl53lb_hap_rng_xtalk_data            *prates  = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (phist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	pcfg    = &(pdevice->cfg.hist_pipe_cfg);
	pcal    = &(pdevice->cfg.xtalk_rate);
	pmeta   = &(pdevice->results.hist_meta);
	pchan   = &(phist->channel);
	pedge   = &(pdevice->results.xmon_edge);
	pevents = &(pdevice->results.xmon_events);
	prates  = &(pdevice->results.rng_xtalk);

	if ((palgo->cfg.xmon_change_max_samples < VL53LB_DEF__HIP_XMON__CHANGE_MAX_SAMPLES__MIN) ||
		(palgo->cfg.xmon_change_max_samples > VL53LB_DEF__HIP_XMON__CHANGE_MAX_SAMPLES__MAX)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HIP_XMON_ERROR_CHANGE_MAX_SAMPLES_INVALID,
			(uint8_t)4);
		return status;
	}

	if (pmeta->bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO,
			(uint8_t)5);
		return status;
	}

	if (pchan->hist__effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_ERROR_RTN_EFFECTIVE_SPADS_IS_ZERO,
			(uint8_t)6);
		return status;
	}

	if ((pdevice->cfg.xtalk_rate.mcps_frac_bits < 12U) ||
		(pdevice->cfg.xtalk_rate.mcps_frac_bits > 20U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CAL_PARM,
			(uint8_t)7);
		return status;
	}

	vl53lb_hip_xmon_rate_clear(
		&(palgo->cfg),
		pcal,
		&(pdevice->results));

	if (pedge->edge_status == 0) {
		VL53LB_HAP_LOGD(
			"Xtalk edge status (%d) is invalid\n",
			pedge->edge_status);
		return status;
	}

	if ((pedge->edge_location < 0) ||
		(pedge->edge_location >= (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS)) {
		VL53LB_HAP_LOGD(
			"Xtalk edge location (%d) is invalid\n",
			pedge->edge_location);
		return status;
	}

	xmon_location = pedge->edge_location;
	xmon_location += (int32_t)pcfg->xtalk_adaptive_edge_offset;

	if ((xmon_location < 0) ||
		(xmon_location >= (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS)) {
		prates->xtalk_monitor_location =
			(int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
		return status;
	}

	prates->xtalk_monitor_location = xmon_location;
	pevents->xtalk_monitor_events =
		phist->events.hist__bin_events[xmon_location];

	amb_var =
		vl53lb_hip_maths_amb_variance_per_bin(
			phist->events.hist__amb_window_events,
			pmeta->amb_events_per_bin_scaler,
			0U);

	xtalk_var = amb_var + pevents->xtalk_monitor_events;

	pevents->xtalk_monitor_sigma = VL53LB_INTEGER_SQRT(xtalk_var);

	 pevents->xtalk_monitor_events =
		(pevents->xtalk_monitor_events > phist->amb.amb_events_per_bin_int) ?
		(pevents->xtalk_monitor_events - phist->amb.amb_events_per_bin_int) : 0U;

	prates->xtalk_monitor_mcps_per_spad =
		vl53lb_hip_xmon_calc_rate_per_spad(
			pevents->xtalk_monitor_events,
			pdevice->results.hist_meta.bin_duration_us,
			(uint32_t)pchan->hist__effective_spad_count,
			palgo->cfg.xmon_rate_gain_corr_factor,
			prates->xtalk_rate_fractional_bits);

	prates->xtalk_monitor_mcps_per_spad_scaled =
		VL53LB_MUL_32X32_32(
			prates->xtalk_monitor_mcps_per_spad,
			(uint32_t)pcfg->xtalk_adaptive_scaler,
			12U);

	prates->xtalk_monitor_mcps_per_spad_sigma =
		vl53lb_hip_xmon_calc_rate_per_spad(
			pevents->xtalk_monitor_sigma,
			pdevice->results.hist_meta.bin_duration_us,
			(uint32_t)pchan->hist__effective_spad_count,
			palgo->cfg.xmon_rate_gain_corr_factor,
			prates->xtalk_rate_fractional_bits);

	vl53lb_hip_xmon_rate_status(
		pcal,
		&(palgo->cfg),
		&(pdevice->results.xmon_edge),
		&(pdevice->results.xmon_window),
		&(pdevice->results.xmon_target),
		prates);

	vl53lb_hip_xmon_adaptive_xtalk_rate(
		pcfg,
		&(palgo->cfg),
		prates);

	return status;
}

int32_t vl53lb_hip_xtalk_monitor_flag(
	struct  vl53lb_hap_algo_input *pdevice,
	struct  vl53lb_hip_xmon_algo  *palgo)
{

	int32_t  status    = VL53LB_HAP_NO_ERR;

	struct  vl53lb_hip_xmon_cfg         *pcfg    = NULL;
	struct  vl53lb_hip_xmon_ip          *pip     = NULL;
	struct  vl53lb_hip_xmon_accum       *paccum  = NULL;
	struct  vl53lb_hap_xmon_stats_data  *pstats  = NULL;
	struct  vl53lb_hap_rng_xtalk_data   *pxtalk  = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__FLAG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__FLAG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	pcfg    = &(palgo->cfg);
	pip     = &(palgo->ip);
	paccum  = &(palgo->accum);
	pstats  = &(pdevice->results.xmon_stats);
	pxtalk  = &(pdevice->results.rng_xtalk);

	if ((pcfg->xmon_change_max_samples < VL53LB_DEF__HIP_XMON__CHANGE_MAX_SAMPLES__MIN) ||
		(pcfg->xmon_change_max_samples > VL53LB_DEF__HIP_XMON__CHANGE_MAX_SAMPLES__MAX)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__FLAG,
			(uint8_t)VL53LB_HIP_XMON_ERROR_CHANGE_MAX_SAMPLES_INVALID,
			(uint8_t)3);
		return status;
	}

	pxtalk->xtalk_monitor_change_flag = 0U;
	paccum->xmon_accum_reset = 0U;

	if (pxtalk->xtalk_monitor_status == 0) {
		VL53LB_HAP_LOGD(
			"Skipping Xtalk monitor sample in valid. Status: %d, Location: %d, Rate: %u\n",
			pxtalk->xtalk_monitor_status,
			pxtalk->xtalk_monitor_location,
			pxtalk->xtalk_monitor_mcps_per_spad_scaled);
			return status;
	}

	paccum->xmon_accum_reset =
		(paccum->xmon_samples >= pcfg->xmon_change_max_samples) ?
		1U :
		pip->xmon_status_init_en;

	if (paccum->xmon_accum_reset > 0U) {
		paccum->xmon_rate_accum = pxtalk->xtalk_monitor_mcps_per_spad;
		paccum->xmon_sigma_accum = pxtalk->xtalk_monitor_mcps_per_spad_sigma;
		paccum->xmon_samples = 1U;
	} else {
		paccum->xmon_rate_accum += pxtalk->xtalk_monitor_mcps_per_spad;
		paccum->xmon_sigma_accum += pxtalk->xtalk_monitor_mcps_per_spad_sigma;
		paccum->xmon_samples++;
	}

	if (paccum->xmon_samples == 0U) {
		pstats->xtalk_stats_mcps_per_spad_mean = 0U;
		pstats->xtalk_stats_mcps_per_spad_sigma = 0U;
	} else {
		pstats->xtalk_stats_mcps_per_spad_mean = paccum->xmon_rate_accum;
		pstats->xtalk_stats_mcps_per_spad_mean += (paccum->xmon_samples >> 1U);
		pstats->xtalk_stats_mcps_per_spad_mean /= paccum->xmon_samples;

		pstats->xtalk_stats_mcps_per_spad_sigma = paccum->xmon_sigma_accum;
		pstats->xtalk_stats_mcps_per_spad_sigma += (paccum->xmon_samples >> 1U);
		pstats->xtalk_stats_mcps_per_spad_sigma /= paccum->xmon_samples;
	}

	if (pstats->xtalk_stats_mcps_per_spad_mean > pip->xmon_rate_datum) {
		paccum->xmon_change_delta =
			pstats->xtalk_stats_mcps_per_spad_mean - pip->xmon_rate_datum;
		paccum->xmon_change_sign = 1U;
		paccum->xmon_change_thresh = pcfg->xmon_change_confidence_thresh_upper;
	} else {
		paccum->xmon_change_delta =
			pip->xmon_rate_datum - pstats->xtalk_stats_mcps_per_spad_mean;
		paccum->xmon_change_sign = 0U;
		paccum->xmon_change_thresh = pcfg->xmon_change_confidence_thresh_lower;
	}

	pstats->xtalk_stats_change_confidence = 0U;

	if (pstats->xtalk_stats_mcps_per_spad_sigma > 0U) {
		pstats->xtalk_stats_change_confidence = (paccum->xmon_change_delta << 4U);
		pstats->xtalk_stats_change_confidence += (pstats->xtalk_stats_mcps_per_spad_sigma >> 1U);
		pstats->xtalk_stats_change_confidence /= pstats->xtalk_stats_mcps_per_spad_sigma;
	}

	pxtalk->xtalk_monitor_change_flag =
		(pstats->xtalk_stats_change_confidence >= paccum->xmon_change_thresh) ?
		1U : 0U;

	pstats->xtalk_stats_samples = paccum->xmon_samples;

	pip->xmon_status_init_en = 0U;

	return status;
}
