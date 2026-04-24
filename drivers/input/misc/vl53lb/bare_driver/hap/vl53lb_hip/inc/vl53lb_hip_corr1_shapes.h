/*******************************************************************************
* @file    vl53lb_hip_corr1_shapes.h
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

#ifndef _VL53LB_HIP_CORR1_SHAPES_H_
#define _VL53LB_HIP_CORR1_SHAPES_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hip_corr1_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_hip_corr1_shape_short(
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pdata);

void vl53lb_hip_corr1_shape_medium(
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pdata);

void vl53lb_hip_corr1_shape_long(
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pdata);

void vl53lb_hip_corr1_shape_extended(
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pdata);

void vl53lb_hip_corr1_shape_rectangular(
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pdata);

#ifdef __cplusplus
}
#endif

#endif
