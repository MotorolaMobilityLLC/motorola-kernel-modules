/*******************************************************************************
* @file    vl53lb_hip_rng_se_internal.h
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

#ifndef __VL53LB_HIP_RNG_SE_INTERNAL_H__
#define __VL53LB_HIP_RNG_SE_INTERNAL_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_rng_se_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_hip_rng_se_calc_phase_sigma(
	uint32_t                          func_id,
	uint32_t                          coeff,
	uint32_t                          sig_events,
	uint32_t                          amb_events,
	struct  vl53lb_hip_rng_se_ffp    *pffp_tmp,
	struct  vl53lb_maths_ffp_u32_t   *pop);

int32_t vl53lb_hip_rng_se_calc_quadrature_sum(
	uint32_t                         func_id,
	struct  vl53lb_hip_rng_se_int   *pint,
	struct  vl53lb_hip_rng_se_ffp   *pffp_tmp);

int32_t vl53lb_hip_rng_se_calc_range_mm(
	uint32_t                         func_id,
	uint32_t                         bin_width_mm,
	struct  vl53lb_maths_ffp_u32_t  *pphase,
	struct  vl53lb_hip_rng_se_ffp   *pffp_tmp,
	struct  vl53lb_hip_rng_se_int   *pop);

#ifdef __cplusplus
}
#endif

#endif
