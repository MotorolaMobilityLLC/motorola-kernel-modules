/*******************************************************************************
* @file    vl53lb_hip_pw_hist_maths.c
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
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_pw_hist_maths.h"
#include "vl53lb_maths_macros.h"

uint32_t vl53lb_hip_pw_hist_calc_median_phase(
	int32_t                         filta0,
	int32_t                         filta1,
	uint32_t                        median_bin)
{

	uint32_t numerator   = (uint32_t)VL53LB_ABS_VALUE(filta0);
	uint32_t denominator = (uint32_t)VL53LB_ABS_VALUE(filta1) + numerator;
	uint32_t phase       = 0U;

	phase =
		vl53lb_hip_maths_div_32d32_32(
			numerator,
			denominator,
			VL53LB_DEF__HIP_PHASE__FRAC_BITS,
			VL53LB_DEF__HIP_PHASE__MAX);

	phase += (median_bin << VL53LB_DEF__HIP_PHASE__FRAC_BITS);

	return phase;
}
