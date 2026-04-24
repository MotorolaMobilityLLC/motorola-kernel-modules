/*******************************************************************************
* @file    vl53lb_hip_rng_se_internal.c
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

#include "vl53lb_hap_platform_log.h"
#include "vl53lb_hap_common_errors.h"

#include "vl53lb_maths.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hip_rng_se_errors.h"
#include "vl53lb_hip_rng_se_defs.h"
#include "vl53lb_hip_rng_se_internal.h"

int32_t vl53lb_hip_rng_se_calc_phase_sigma(
	uint32_t                         func_id,
	uint32_t                         coeff,
	uint32_t                         sig_events,
	uint32_t                         amb_events,
	struct  vl53lb_hip_rng_se_ffp   *pffp_tmp,
	struct  vl53lb_maths_ffp_u32_t  *pop)
{

	int32_t  status = VL53LB_HAP_NO_ERR;
	int32_t  maths_status = VL53LB_HAP_NO_ERR;
	uint32_t sum_events = 0U;

	sum_events = sig_events + amb_events;
	if (sum_events > VL53LB_DEF__RNG_SIGMA_EVENTS__MAX) {
		sum_events = VL53LB_DEF__RNG_SIGMA_EVENTS__MAX;
	}

	vl53lb_maths_ffp_set_u32(
		sum_events,
		0U,
		&(pffp_tmp->tmp0));

	vl53lb_maths_ffp_opt_u32(
		&(pffp_tmp->tmp0),
		&(pffp_tmp->tmp1));

	vl53lb_maths_ffp_set_u32(
		coeff,
		12U,
		&(pffp_tmp->tmp0));

	maths_status =
		vl53lb_maths_ffp_mult_u32(
			&(pffp_tmp->tmp0),

			&(pffp_tmp->tmp1),

			&(pffp_tmp->tmp2));

	if (maths_status) {
		status =
			vl53lb_hap_error_handler(
				VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
				(uint8_t)func_id,
				(uint8_t)maths_status,
				1U);
		return status;
	}

	vl53lb_maths_ffp_sqrt_u32(
		&(pffp_tmp->tmp2),
		&(pffp_tmp->tmp3));

	if (sig_events == 0) {
		vl53lb_maths_ffp_set_u32(0U, 0U, pop);
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		sig_events,
		0U,
		&(pffp_tmp->tmp0));

	maths_status =
		vl53lb_maths_ffp_div_u32(
			&(pffp_tmp->tmp3),
			&(pffp_tmp->tmp0),
			pop);

	if (maths_status) {
		status =
			vl53lb_hap_error_handler(
				VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
				(uint8_t)func_id,
				(uint8_t)maths_status,
				2U);
	}

	return status;
}

int32_t vl53lb_hip_rng_se_calc_quadrature_sum(
	uint32_t                         func_id,
	struct  vl53lb_hip_rng_se_int   *pint,
	struct  vl53lb_hip_rng_se_ffp   *pffp_tmp)
{

	int32_t  status = VL53LB_HAP_NO_ERR;
	int32_t  maths_status = VL53LB_HAP_NO_ERR;

	maths_status =
		vl53lb_maths_ffp_mult_u32(
			&(pint->ref_phase_sigma),
			&(pint->ref_phase_sigma),
			&(pffp_tmp->tmp0));

	if (maths_status) {
		status =
			vl53lb_hap_error_handler(
				VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
				(uint8_t)func_id,
				(uint8_t)maths_status,
				(uint8_t)1U);
		return status;
	}

	maths_status =
		vl53lb_maths_ffp_mult_u32(
			&(pint->rtn_phase_sigma),
			&(pint->rtn_phase_sigma),
			&(pffp_tmp->tmp1));

	if (maths_status) {
		status =
			vl53lb_hap_error_handler(
				VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
				(uint8_t)func_id,
				(uint8_t)maths_status,
				(uint8_t)2U);
		return status;
	}

	maths_status =
		vl53lb_maths_ffp_add_u32(
			&(pffp_tmp->tmp0),
			&(pffp_tmp->tmp1),
			&(pffp_tmp->tmp2));

	if (maths_status) {
		status =
			vl53lb_hap_error_handler(
				VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
				(uint8_t)func_id,
				(uint8_t)maths_status,
				(uint8_t)3U);
		return status;
	}

	vl53lb_maths_ffp_sqrt_u32(
		&(pffp_tmp->tmp2),
		&(pint->rng_phase_sigma));

	return status;
}

int32_t vl53lb_hip_rng_se_calc_range_mm(
	uint32_t                          func_id,
	uint32_t                          bin_width_mm,
	struct  vl53lb_maths_ffp_u32_t   *pphase,
	struct  vl53lb_hip_rng_se_ffp    *pffp_tmp,
	struct  vl53lb_hip_rng_se_int    *pop)
{

	int32_t  status = VL53LB_HAP_NO_ERR;
	int32_t  maths_status = VL53LB_HAP_NO_ERR;

	vl53lb_maths_ffp_set_u32(
		bin_width_mm,
		9U,
		&(pffp_tmp->tmp0));

	maths_status =
		vl53lb_maths_ffp_mult_u32(
			&(pffp_tmp->tmp0),
			pphase,
			&(pffp_tmp->tmp1));

	if (maths_status) {
		status =
			vl53lb_hap_error_handler(
				VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID,
				(uint8_t)func_id,
				(uint8_t)maths_status,
				(uint8_t)1U);
		return status;
	}

	pop->range_sigma_mm =
		vl53lb_maths_ffp_get_u32(
			&(pffp_tmp->tmp1),
			VL53LB_DEF__RNG_SIGMA_MM__FRAC_BITS);

	return status;
}
