/*******************************************************************************
* @file    vl53lb_hip_xtalk_shape_internal.c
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
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_xtalk_shape_internal.h"
#include "vl53lb_hip_xtalk_shape_errors.h"

void vl53lb_hip_xtalk_shape_clear(
	const uint32_t                        median_bin,
	const uint32_t                        bin_width_mm,
	struct  vl53lb_hap_xtalk_shape_data  *pshape)
{

	memset(pshape,  0U, sizeof(struct vl53lb_hap_xtalk_shape_data));

	pshape->shape_no_of_bins = VL53LB_DEF__SHAPE_MAX_BINS;
	pshape->shape_bin_width_mm = bin_width_mm;
	pshape->shape_median_phase =
		median_bin << VL53LB_DEF__HIP_PHASE__FRAC_BITS;
	pshape->shape_median_phase += VL53LB_DEF__HIP_PHASE__ROUND;
}
