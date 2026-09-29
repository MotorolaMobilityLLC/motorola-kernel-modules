/*******************************************************************************
* @file    vl53lb_hip_xmon_internal.c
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
#include "vl53lb_hip_xmon_errors.h"
#include "vl53lb_hip_xmon_internal.h"

void vl53lb_hip_xmon_accum_clear(
	struct vl53lb_hip_xmon_accum  *pdata)
{

	memset(
		pdata,
		0U,
		sizeof(struct vl53lb_hip_xmon_accum));
}

void vl53lb_hip_xmon_rate_clear(
	struct vl53lb_hip_xmon_cfg                  *pcfg,
	struct vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct vl53lb_hap_device_results            *presults)
{
	struct  vl53lb_hap_xmon_events_data  *pevents = &(presults->xmon_events);
	struct  vl53lb_hap_rng_xtalk_data    *prates  = &(presults->rng_xtalk);

	pevents->xtalk_monitor_events = 0U;
	pevents->xtalk_monitor_sigma  = 0U;

	prates->xtalk_monitor_mcps_per_spad = 0U;
	prates->xtalk_monitor_mcps_per_spad_sigma = 0U;
	prates->xtalk_monitor_mcps_per_spad_scaled = 0U;
	prates->xtalk_monitor_location = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	prates->xtalk_monitor_status = 0;
	prates->xtalk_monitor_change_flag = 0;

	prates->xtalk_applied_mcps_per_spad = pcal->mcps_per_spad_default;
	prates->xtalk_rate_fractional_bits  = pcal->mcps_frac_bits;

	if (pcfg->xadapt_update_mode_sel > 0U) {
		VL53LB_HAP_LOGD(
			"Always using previous value\n");
		prates->xtalk_adaptive_use_default   = 0U;
	} else {
		prates->xtalk_adaptive_mcps_per_spad = 0U;
		prates->xtalk_adaptive_use_default   = 1U;
	}
}

void vl53lb_hip_xmon_calc_xmon_rate_datum(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_hist_pipe_cfg             *pcfg,
	struct  vl53lb_hip_xmon_ip                   *pip)
{

	uint32_t cal_rate    = pcal->mcps_per_spad_default;
	uint64_t rate_scaler = (uint64_t)pcfg->xtalk_adaptive_scaler;
	uint64_t rate_datum  = 0U;

	rate_datum  = (uint64_t)cal_rate << 12U;
	rate_datum += (rate_scaler >> 1U);
	rate_datum =
		(rate_scaler > 0U) ?
		(VL53LB_DIV_64D64_64(rate_datum, rate_scaler)) : 0U;

	if (rate_datum > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_datum = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate datum above max, clamped to max\n");
	}

	pip->xmon_rate_datum = (uint32_t)rate_datum;
	pip->xmon_status_init_en = 1U;
}

uint32_t vl53lb_hip_xmon_calc_rate_per_spad(
	uint32_t events,
	uint32_t duration_us,
	uint32_t effective_spad_count,
	uint32_t rate_gain_corr_factor,
	uint32_t frac_bits)
{

	uint32_t rate_mcps = 0U;
	uint32_t rate_mcps_scaled = 0U;
	uint32_t rate_mcps_per_spad = 0U;

	rate_mcps =
		vl53lb_hip_maths_rate_mcps_24bit(
			events,
			duration_us,
			frac_bits);

	rate_mcps_scaled =
		VL53LB_MUL_32X32_32(
			rate_mcps,
			rate_gain_corr_factor,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	if (rate_mcps_scaled > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_scaled = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate MCPS above max, clamped to max\n");
	}

	rate_mcps_per_spad =
		vl53lb_hip_maths_rate_mcps_per_spad(
			rate_mcps_scaled,
			effective_spad_count);

	if (rate_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_per_spad = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate MCPS per SPAD above max, clamped to max\n");
	}

	return rate_mcps_per_spad;
}

void vl53lb_hip_xmon_rate_status(
	struct vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct vl53lb_hip_xmon_cfg                  *pcfg,
	struct vl53lb_hap_xmon_edge_data            *pedge,
	struct vl53lb_hap_xmon_window_data          *pwindow,
	struct vl53lb_hap_rng_target_data           *ptarget,
	struct vl53lb_hap_rng_xtalk_data            *prates)
{

	int32_t is_edge_valid = pedge->edge_status;
	int32_t is_rate_valid   = 0;
	int32_t is_width_valid  = 0;
	int32_t is_range_valid  = 0;
	int32_t is_target_valid = 0;

	is_rate_valid =
		((prates->xtalk_monitor_mcps_per_spad_scaled >= pcal->mcps_per_spad_min) &&
		(prates->xtalk_monitor_mcps_per_spad_scaled <= pcal->mcps_per_spad_max)) ?
		1 : 0;

	is_width_valid =
		((pwindow->width_bins > 0) &&
		(pwindow->width_bins <= pcfg->xmon_thresh_max_width_bins)) ?
		1 : 0;

	is_range_valid =
		(ptarget->range.median_range_mm <= pcfg->xmon_thresh_max_range_mm) ?
		1 : 0;

	is_target_valid =
		(ptarget->range.target_status >= VL53LB_TARGET_STATUS__VALID) ?
		1 : 0;

	prates->xtalk_monitor_status =
		(is_edge_valid && is_rate_valid && is_width_valid && is_range_valid && is_target_valid) ?
		1 : 0;
}

void vl53lb_hip_xmon_adaptive_xtalk_rate(
	struct vl53lb_hap_hist_pipe_cfg    *phist_cfg,
	struct vl53lb_hip_xmon_cfg         *palgo_cfg,
	struct vl53lb_hap_rng_xtalk_data   *prates)
{

	int32_t  is_monitor_valid = prates->xtalk_monitor_status;
	uint8_t  src_select = phist_cfg->xtalk_corr_mode.src_select;
	uint32_t update_mode_sel = palgo_cfg->xadapt_update_mode_sel;

	if (src_select == VL53LB_HIP_XTALK_CORR_SRC_SEL__ADAPTIVE) {

		if (is_monitor_valid > 0) {

			prates->xtalk_adaptive_use_default = 0U;
			prates->xtalk_adaptive_mcps_per_spad =
				prates->xtalk_monitor_mcps_per_spad_scaled;

		} else if (update_mode_sel > 0) {

			prates->xtalk_adaptive_use_default = 0U;

		} else {
			prates->xtalk_adaptive_use_default   = 1U;
			prates->xtalk_adaptive_mcps_per_spad = 0U;
		}

	} else {

		prates->xtalk_adaptive_use_default   = 1U;
		prates->xtalk_adaptive_mcps_per_spad = 0U;
	}
}
