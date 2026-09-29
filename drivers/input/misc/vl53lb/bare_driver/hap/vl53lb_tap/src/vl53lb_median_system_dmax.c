/*******************************************************************************
* @file    vl53lb_median_system_dmax.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_med_dmax_errors.h"
#include "vl53lb_maths.h"
#include "vl53lb_med_dmax_luts.h"
#include "vl53lb_med_dmax_version.h"
#include "vl53lb_med_dmax_internal.h"
#include "vl53lb_median_system_dmax.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_med_dmax_get_version(struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_MED_DMAX_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_MED_DMAX_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_MED_DMAX_DEF__VERSION__MINOR;
	pversion->build = VL53LB_MED_DMAX_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_MED_DMAX_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_med_dmax_set_defaults(
	struct  vl53lb_med_dmax_dev  *palgo)
{
	int32_t status = VL53LB_MED_DMAX_NO_ERROR;

	struct vl53lb_med_dmax_cfg  *pcfg = NULL;
	struct vl53lb_med_dmax_ip   *pip = NULL;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pcfg = &(palgo->cfg);
	pip = &(palgo->ip);

	pcfg->dmax_amb_mode_sel = VL53LB_DMAX_AMB_MODE_SEL__SYSTEM_MODEL;

	pcfg->dmax_amb_source_sel = VL53LB_DMAX_AMB_SOURCE_SEL__RATE;

	pcfg->dmax_amb_op_reflectance_pc = 13U;

	pcfg->dmax_amb_range_scaler = 750U;

	pcfg->dmax_wrap__max_zero_phase = 9U << 4U;

	pcfg->dmax_wrap__max_phase_margin = 2U << 4U;

	pip->target_reflectance_pc = 13U << 4U;

	pip->dcr_mcps_per_spad = 2097U;
	pip->dcr_rate_fractional_bits = 20U;

	return status;
}

int32_t vl53lb_median_system_dmax(
	struct  vl53lb_hap_algo_input          *pdevice,
	struct  vl53lb_med_dmax_dev            *palgo)
{

	int32_t status = VL53LB_MED_DMAX_NO_ERROR;
	uint32_t timing__cal_select = 0U;
	struct vl53lb_hap_device_cfg          *pdevice_cfg = NULL;
	struct vl53lb_hap_device_results      *pdevice_results = NULL;
	struct vl53lb_hap_device_calibration  *pdevice_cal = NULL;
	struct vl53lb_hap_calibration_offset  *pcal_offset = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pdevice_cfg = &(pdevice->cfg);
	pdevice_results = &(pdevice->results);
	pdevice_cal = &(pdevice->cal);
	pcal_offset = &(pdevice_cal->cal_offset);
	timing__cal_select = (uint32_t)pdevice_cfg->timing.cal_select;
	if (timing__cal_select >= VL53LB_DEF__CAL_OFFSET__DATA_SETS)
	{
		return vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_CAL_SELECT,
			(uint8_t)0);
	}

	vl53lb_dmax_calc_wrap_dmax_mm(
		pdevice_cfg,
		pdevice_results,
		&(palgo->cfg),
		&(palgo->wrap_int),
		&(palgo->op));

	status = vl53lb_dmax_calc_amb_rate_mcps_per_spad(
			pdevice_results,
			&(palgo->cfg),
			&(palgo->ffp_tmp),
			&(palgo->amb_rate));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_amb_rate_mcps_per_spad failed\n");
		return status;
	}

	status = vl53lb_dmax_calc_dss_effective_spad_count(
			pdevice_cfg,
			&(pdevice_cal->cal_dss),
			&(palgo->cfg),
			&(palgo->ip),
			&(palgo->amb_rate),
			&(palgo->dss_int),
			&(palgo->dss_op));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_dss_effective_spad_count failed\n");
		return status;
	}

	vl53lb_dmax_calc_cal_rate_scaler(
		&(pdevice_cal->cal_offset),
		&(palgo->cfg),
		&(palgo->amb_int));

	status =
		vl53lb_dmax_calc_sig_events_scaler(
			pdevice_results,
			&(palgo->ffp_tmp),
			&(palgo->dss_op),
			&(palgo->amb_int));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_sig_events_scaler failed\n");
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		(uint32_t)pcal_offset->rate_mcps_per_spad[timing__cal_select],
		(uint32_t)pcal_offset->rate_fractional_bits[timing__cal_select],
		&(palgo->amb_int.cal_rate_mcps_per_spad));

	status =  vl53lb_dmax_calc_sig_events_1m(
			&(palgo->amb_int),
			&(palgo->events));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_sig_events_1m failed\n");
		return status;
	}

	status = vl53lb_dmax_calc_amb_events_scaler(
			pdevice_results,
			&(palgo->cfg),
			&(palgo->ip),
			&(palgo->dss_op),
			&(palgo->ffp_tmp),
			&(palgo->amb_int));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_amb_events_scaler failed\n");
		return status;
	}

	status = vl53lb_dmax_calc_amb_events(
			&(palgo->amb_rate),
			&(palgo->amb_int),
			&(palgo->ffp_tmp),
			&(palgo->events));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_amb_events failed\n");
		return status;
	}

	status = vl53lb_dmax_calc_dcr_events_scaler(
			pdevice_results,
			&(palgo->cfg),
			&(palgo->dss_op),
			&(palgo->ffp_tmp),
			&(palgo->amb_int));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_dcr_events_scaler failed\n");
		return status;
	}

	status = vl53lb_dmax_calc_dcr_events(
			&(palgo->cfg),
			&(palgo->ip),
			&(palgo->amb_rate),
			&(palgo->amb_int),
			&(palgo->ffp_tmp),
			&(palgo->events));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_dcr_events failed\n");
		return status;
	}

	status =
		vl53lb_dmax_calc_amb_dmax_mm(
			pdevice_cfg,
			&(palgo->cfg),
			&(palgo->events),
			&(palgo->ffp_tmp),
			&(palgo->amb_int),
			&(palgo->op));
	if (status != VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_dmax_calc_amb_dmax_mm failed\n");
		return status;
	}

	vl53lb_calc_system_dmax(&(palgo->op));

	return status;
}
