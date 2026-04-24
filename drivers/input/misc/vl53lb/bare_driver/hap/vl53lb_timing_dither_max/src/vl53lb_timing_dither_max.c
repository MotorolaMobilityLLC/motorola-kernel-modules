/*******************************************************************************
* @file    vl53lb_timing_dither_max.c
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

#include "vl53lb_td_errors.h"
#include "vl53lb_maths.h"
#include "vl53lb_td_version.h"
#include "vl53lb_td_internal.h"
#include "vl53lb_timing_dither_max.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_td_get_version(
		struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_TD_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_TD_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_TD_DEF__VERSION__MINOR;
	pversion->build = VL53LB_TD_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_TD_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_td_set_defaults(
	struct  vl53lb_td_dev_t  *palgo)
{
	int32_t status = VL53LB_TD_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	vl53lb_td_set_cfg_defaults(&(palgo->cfg));

	return status;
}

int32_t vl53lb_timing_dither_max(
	uint32_t                        timing__req_tint_us,
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_td_dev_t        *palgo)
{

	int32_t status = VL53LB_TD_NO_ERROR;
	uint32_t timing__cal_select = 0U;
	struct vl53lb_hap_device_cfg         *pdevice_cfg = NULL;
	struct vl53lb_hap_device_calibration *pdevice_cal = NULL;

	status =
		vl53lb_td_check_input(
			timing__req_tint_us,
			pdevice,
			palgo);

	if (status < VL53LB_TD_NO_ERROR) {
		VL53LB_HAP_LOGD("vl53lb_td_check_input failed\n");
		return status;
	}
	pdevice_cfg = &(pdevice->cfg);
	pdevice_cal = &(pdevice->cal);
	timing__cal_select = (uint32_t)pdevice_cfg->timing.cal_select;

	pdevice_cfg->timing.req_tint = timing__req_tint_us;

	vl53lb_td_calc_timing(
		pdevice_cfg,
		&(palgo->timing));

	vl53lb_td_calc_bin_width_mm(
		pdevice_cfg,
		&(palgo->timing));

	vl53lb_td_calc_wrap_distance(
		&(palgo->cfg),
		&(palgo->timing),
		&(palgo->distance));

	vl53lb_td_calc_cal_rate_scaler(
		&(pdevice_cal->cal_offset),
		&(palgo->cfg),
		&(palgo->distance),
		&(palgo->td_int));

	status =
		vl53lb_td_calc_sig_events_scaler(
			pdevice_cal->cal_dss.dss_max_light_effective_spads,
			pdevice_cfg,
			&(palgo->cfg),
			&(palgo->timing),
			&(palgo->ffp_tmp),
			&(palgo->td_int));

	if (status < VL53LB_TD_NO_ERROR) {
		VL53LB_HAP_LOGD("vl53lb_td_calc_sig_events_scaler failed\n");
		return status;
	}

	status =
		vl53lb_td_set_cal_rate(
			timing__cal_select,
			&(pdevice_cal->cal_offset),
			&(palgo->td_int));

	if (status < VL53LB_TD_NO_ERROR) {
		VL53LB_HAP_LOGD("vl53lb_td_set_cal_rate failed\n");
		return status;
	}

	status =
		vl53lb_td_calc_sig_events(
			&(palgo->td_int),
			&(palgo->events));

	if (status < VL53LB_TD_NO_ERROR) {
		VL53LB_HAP_LOGD("vl53lb_td_calc_sig_events failed\n");
		return status;
	}

	status =
		vl53lb_td_calc_tidther_max(
			pdevice_cfg,
			&(palgo->cfg),
			&(palgo->timing),
			&(palgo->events),
			&(palgo->ffp_tmp),
			&(palgo->td_tmp),
			&(palgo->op));

	if (status < VL53LB_TD_NO_ERROR) {
		VL53LB_HAP_LOGD("vl53lb_td_calc_tidther_max failed\n");
		return status;
	}

	vl53lb_td_calc_vcsel_shot_avg(
		&(palgo->timing),
		&(palgo->op));

	pdevice_cfg->vcsel_timing.tdither_max =
		(uint8_t)palgo->op.vcsel_timing__tdither_max;

	return status;
}
