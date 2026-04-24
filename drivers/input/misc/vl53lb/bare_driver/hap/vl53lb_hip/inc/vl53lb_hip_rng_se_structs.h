/*******************************************************************************
* @file    vl53lb_hip_rng_se_structs.h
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

#ifndef __VL53LB_HIP_RNG_SE_STRUCTS_H__
#define __VL53LB_HIP_RNG_SE_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_maths_structs.h"
#include "vl53lb_hip_rng_se_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_rng_se_cfg {

	uint32_t   rng_sigma_est_coeff;
};

struct vl53lb_hip_rng_se_ffp {
	struct vl53lb_maths_ffp_u32_t tmp0;
	struct vl53lb_maths_ffp_u32_t tmp1;
	struct vl53lb_maths_ffp_u32_t tmp2;
	struct vl53lb_maths_ffp_u32_t tmp3;
};

struct vl53lb_hip_rng_se_int {

	struct vl53lb_maths_ffp_u32_t ref_phase_sigma;

	struct vl53lb_maths_ffp_u32_t rtn_phase_sigma;

	struct vl53lb_maths_ffp_u32_t rng_phase_sigma;

	uint32_t   range_sigma_mm;
};

struct vl53lb_hip_rng_se_op {

	uint32_t   ref_sigma_est_mm;

	uint32_t   rtn_sigma_est_mm;

	uint32_t   rng_sigma_est_mm;
};

#ifdef __cplusplus
}
#endif

#endif
