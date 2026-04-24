/*******************************************************************************
* @file    vl53lb_xc1_maths.h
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

#ifndef __VL53LB_XC1_MATHS_H__
#define __VL53LB_XC1_MATHS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_xc1_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t vl53lb_xc1_maths_div_and_clip_u32(
	uint32_t   ip_value,
	uint32_t   ip_divisor,
	uint32_t   upper_clip);

int32_t vl53lb_xc1_maths_div_and_clip_s32(
	int32_t   ip_value,
	int32_t   ip_divisor,
	int32_t   lower_clip,
	int32_t   upper_clip);

uint64_t vl53lb_xc1_maths_div_and_clip_u64(
	uint64_t   ip_value,
	uint64_t   ip_divisor,
	uint64_t   upper_clip);

int32_t vl53lb_xc1_maths_linear_interp(
	int32_t   x,
	int32_t   x0,
	int32_t   x1,
	int32_t   y0,
	int32_t   y1);

int32_t vl53lb_xc1_maths_ln(
	int32_t  ip_value);

int32_t vl53lb_xc1_maths_exp(
	int32_t  ip_value);

#ifdef __cplusplus
}
#endif

#endif
