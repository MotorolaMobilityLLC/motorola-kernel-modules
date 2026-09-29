/*******************************************************************************
* @file    vl53lb_hip_reflectance_estimator.c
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
#include "vl53lb_hip_refl_est_defs.h"
#include "vl53lb_hip_refl_est_errors.h"
#include "vl53lb_hip_refl_est_version.h"
#include "vl53lb_hip_refl_est_internal.h"
#include "vl53lb_hip_reflectance_estimator.h"

int32_t vl53lb_hip_reflectance_estimator_get_version(
	struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_HIP_REFL_EST_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_REFL_EST_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_REFL_EST_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_REFL_EST_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_reflectance_estimator_set_defaults(
	struct  vl53lb_hip_refl_est_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	palgo->cfg.rate_temp_gain_corr_factor = 31;

	palgo->cfg.rate_ctrl_temp_comp_en = 1U;

	status =
		vl53lb_hip_reflectance_estimator_set_input(
			4096U,

			palgo);

	return status;
}

int32_t vl53lb_hip_reflectance_estimator_set_input(
	uint32_t                           coverglass_transmission,
	struct  vl53lb_hip_refl_est_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__SET_INPUT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if ((coverglass_transmission == 0U) ||
		(coverglass_transmission > 4096U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__SET_INPUT,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			(uint8_t)2);
		return status;
	}

	palgo->ip.coverglass_transmission = coverglass_transmission;

	return status;
}

int32_t vl53lb_hip_reflectance_estimator_start_rng_init(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hip_refl_est_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;
	uint32_t cal_select = 0U;
	int32_t  cal_distance_mm = 0;
	uint32_t cal_reflect_pc = 0U;
	uint32_t cal_rate_frac_bits = 0U;
	uint32_t cal_rate_mcps_per_spad = 0U;
	uint32_t down_shift = 0U;

	struct vl53lb_hap_calibration_offset *pcal = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	pcal = &pdevice->cal.cal_offset;
	cal_select = pdevice->results.cfg_meta.cal_select;

	if (cal_select >= VL53LB_DEF__CAL_OFFSET__DATA_SETS) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_INVALID_CAL_SELECT,
			(uint8_t)3);
		return status;
	}

	cal_rate_frac_bits = (uint32_t)pcal->rate_fractional_bits[cal_select];

	if ((cal_rate_frac_bits < 12U) ||
		(cal_rate_frac_bits > 20U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CAL_PARM,
			(uint8_t)4);
		return status;
	}

	cal_distance_mm = (int32_t)pcal->distance_mm;

	if (cal_distance_mm < 0) {
		cal_distance_mm = 0;
		VL53LB_HAP_LOGD(
			"cal_distance_mm clipped to %d", cal_distance_mm);
	} else if (cal_distance_mm > VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__MAX) {
		cal_distance_mm = VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__MAX;
		VL53LB_HAP_LOGD(
			"cal_distance_mm clipped to %d", cal_distance_mm);
	}
	palgo->cal.distance_mm = (uint32_t)cal_distance_mm;

	cal_reflect_pc = (uint32_t)pcal->reflectance_pc;
	cal_reflect_pc += (1U << 1U);

	cal_reflect_pc >>= 2U;

	if (cal_reflect_pc > VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__MAX) {
		cal_reflect_pc = VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__MAX;
		VL53LB_HAP_LOGD(
			"cal_reflect_pc clipped to %u", cal_reflect_pc);
	}

	palgo->cal.reflectance_pc = cal_reflect_pc;

	cal_rate_mcps_per_spad = pcal->rate_mcps_per_spad[cal_select];

	if (cal_rate_frac_bits > VL53LB_DEF__REFL_EST_CAL_RATE_FRAC_BITS) {
		down_shift = cal_rate_frac_bits - VL53LB_DEF__REFL_EST_CAL_RATE_FRAC_BITS;
		cal_rate_mcps_per_spad >>= down_shift;
	}

	if (cal_rate_mcps_per_spad > VL53LB_DEF__REFL_EST_CAL_RATE_MCPS_PER_SPAD__MAX) {
		cal_rate_mcps_per_spad = VL53LB_DEF__REFL_EST_CAL_RATE_MCPS_PER_SPAD__MAX;
		VL53LB_HAP_LOGD(
			"cal_rate_mcps_per_spad clipped to %u", cal_rate_mcps_per_spad);
	}
	palgo->cal.rate_mcps_per_spad = (uint32_t)cal_rate_mcps_per_spad;

	palgo->cal.rate_fractional_bits = VL53LB_DEF__REFL_EST_CAL_RATE_FRAC_BITS;
	palgo->cal.silicon_temp_degc =
		(int32_t)pcal->silicon_temp_degc[cal_select];

	return status;
}

int32_t vl53lb_hip_reflectance_estimator_main(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_refl_est_algo     *palgo,
	struct  vl53lb_hap_rng_target_data   *ptgt)
{

	int32_t  status    = VL53LB_HAP_NO_ERR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (ptgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if ((palgo->cfg.rate_temp_gain_corr_factor < -4096) ||
		(palgo->cfg.rate_temp_gain_corr_factor >  4096)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			(uint8_t)4);
		return status;
	}

	if ((palgo->ip.coverglass_transmission == 0U) ||
		(palgo->ip.coverglass_transmission > 4096U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			(uint8_t)5);
		return status;
	}

	if ((palgo->cal.rate_fractional_bits < 12U) ||
		(palgo->cal.rate_fractional_bits > 20U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CAL_PARM,
			(uint8_t)6);
		return status;
	}

	if ((pdevice->results.rng_common.rate_fractional_bits < 12U) ||
		(pdevice->results.rng_common.rate_fractional_bits > 20U)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_REFLECTANCE_EST_ID,
			VL53LB_HIP_REFL_EST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM,
			(uint8_t)7);
		return status;
	}

	vl53lb_hip_refl_est_temperature_comp(
		pdevice->results.rng_meta.silicon_temperature_degc_end,
		palgo->cfg.rate_temp_gain_corr_factor,
		palgo->cfg.rate_ctrl_temp_comp_en,
		palgo->ip.coverglass_transmission,
		palgo);

	vl53lb_hip_refl_est_calc_reflectance(
		ptgt->rate_uncomp.peak_rate_mcps_per_spad_uncomp,
		pdevice->results.rng_common.rate_fractional_bits,
		ptgt->range.median_range_mm,
		palgo);

	ptgt->range.target_reflectance_pc =
		palgo->op.target_reflectance_pc;

	return status;
}
