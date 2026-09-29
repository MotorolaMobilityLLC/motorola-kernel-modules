/*******************************************************************************
* @file    vl53lb_hip_rng_sigma_est.c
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
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"

#include "vl53lb_hip_rng_se_errors.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_rng_se_version.h"
#include "vl53lb_hip_rng_se_internal.h"
#include "vl53lb_hip_rng_sigma_est.h"

int32_t vl53lb_hip_rng_sigma_est_get_version(
		struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_HAP_NO_ERR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_HIP_RNG_SE_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_RNG_SE_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_RNG_SE_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_RNG_SE_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_rng_sigma_est_set_config(
	uint32_t                         distance_mode,
	struct  vl53lb_hip_rng_se_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	struct vl53lb_hip_rng_se_cfg  *pcfg = NULL;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pcfg = &(palgo->cfg);

	switch (distance_mode) {

	case VL53LB_DISTANCE_MODE__SHORT:
		pcfg->rng_sigma_est_coeff = 18227U;
		break;

	case VL53LB_DISTANCE_MODE__MEDIUM:
		pcfg->rng_sigma_est_coeff = 11469U;
		break;

	case VL53LB_DISTANCE_MODE__LONG:
		pcfg->rng_sigma_est_coeff = 11428U;
		break;

	case VL53LB_DISTANCE_MODE__EXTENDED:
		pcfg->rng_sigma_est_coeff = 11428U;
		break;

	default:
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_INVALID_DISTANCE_MODE,
			(uint8_t)2U);
		break;
	}

	return status;
}

int32_t vl53lb_hip_rng_sigma_est_set_defaults(
		struct  vl53lb_hip_rng_se_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	status =
		vl53lb_hip_rng_sigma_est_set_config(
			VL53LB_DISTANCE_MODE__LONG,
			palgo);

	return status;
}

int32_t vl53lb_hip_rng_sigma_est_main(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hap_rng_target_data   *pref_tgt,
	struct  vl53lb_hap_rng_target_data   *prtn_tgt,
	struct  vl53lb_hip_rng_se_algo       *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;
	struct   vl53lb_hap_hist_meta_data  *pmeta = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (pref_tgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (prtn_tgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	pmeta = &(pdevice->results.hist_meta);

	if (pmeta->bin_width_mm == 0U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_ERROR_BIN_WIDTH_MM_IS_ZERO,
			(uint8_t)5U);
		return status;
	}

	if ((palgo->cfg.rng_sigma_est_coeff < VL53LB_DEF__RNG_SIGMA_COEFF__MIN) ||
		(palgo->cfg.rng_sigma_est_coeff > VL53LB_DEF__RNG_SIGMA_COEFF__MAX)) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
			VL53LB_HIP_RNG_SE_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HIP_RNG_SE_ERROR_RNG_SIGMA_COEFF_INVALID,
			(uint8_t)6U);
		return status;
	}

	status =
		vl53lb_hip_rng_se_calc_phase_sigma(
			VL53LB_HIP_RNG_SE_FUNC_ID__REF_PHASE_SIGMA,
			palgo->cfg.rng_sigma_est_coeff,
			pref_tgt->events.sig_events,
			pref_tgt->events.amb_events,
			&(palgo->ffp_tmp),
			&(palgo->se_int.ref_phase_sigma));

	if (status < VL53LB_HAP_NO_ERR) {
		VL53LB_HAP_LOGD(
			"ref::calc_phase_sigma failed::%i", status);
		return status;
	}

	status =
		vl53lb_hip_rng_se_calc_phase_sigma(
			VL53LB_HIP_RNG_SE_FUNC_ID__RTN_PHASE_SIGMA,
			palgo->cfg.rng_sigma_est_coeff,
			prtn_tgt->events.sig_events,
			prtn_tgt->events.amb_events,
			&(palgo->ffp_tmp),
			&(palgo->se_int.rtn_phase_sigma));

	if (status < VL53LB_HAP_NO_ERR) {
		VL53LB_HAP_LOGD(
			"rtn::calc_phase_sigma failed::%i", status);
		return status;
	}

	status =
		vl53lb_hip_rng_se_calc_quadrature_sum(
			VL53LB_HIP_RNG_SE_FUNC_ID__RNG_PHASE_SIGMA,
			&(palgo->se_int),
			&(palgo->ffp_tmp));

	if (status < VL53LB_HAP_NO_ERR) {
		VL53LB_HAP_LOGD(
			"rng::calc_quadrature_sum failed::%i", status);
		return status;
	}

	status =
		vl53lb_hip_rng_se_calc_range_mm(
			VL53LB_HIP_RNG_SE_FUNC_ID__REF_SIGMA_EST_MM,
			(uint32_t)pmeta->bin_width_mm,
			&(palgo->se_int.ref_phase_sigma),
			&(palgo->ffp_tmp),
			&(palgo->se_int));

	if (status < VL53LB_HAP_NO_ERR) {
		VL53LB_HAP_LOGD(
			"ref::calc_range_mm failed::%i", status);
		return status;
	}

	palgo->op.ref_sigma_est_mm = palgo->se_int.range_sigma_mm;

	status =
		vl53lb_hip_rng_se_calc_range_mm(
			VL53LB_HIP_RNG_SE_FUNC_ID__RTN_SIGMA_EST_MM,
			(uint32_t)pmeta->bin_width_mm,
			&(palgo->se_int.rtn_phase_sigma),
			&(palgo->ffp_tmp),
			&(palgo->se_int));

	if (status < VL53LB_HAP_NO_ERR) {
		VL53LB_HAP_LOGD(
			"rtn::calc_range_mm failed::%i", status);
		return status;
	}

	palgo->op.rtn_sigma_est_mm = palgo->se_int.range_sigma_mm;

	status =
		vl53lb_hip_rng_se_calc_range_mm(
			VL53LB_HIP_RNG_SE_FUNC_ID__RNG_SIGMA_EST_MM,
			(uint32_t)pmeta->bin_width_mm,
			&(palgo->se_int.rng_phase_sigma),
			&(palgo->ffp_tmp),
			&(palgo->se_int));

	if (status < VL53LB_HAP_NO_ERR) {
		VL53LB_HAP_LOGD(
			"rng::calc_range_mm failed::%i", status);
		return status;
	}

	palgo->op.rng_sigma_est_mm = palgo->se_int.range_sigma_mm;
	prtn_tgt->range.median_sigma_mm = palgo->op.rng_sigma_est_mm;

	return status;
}
