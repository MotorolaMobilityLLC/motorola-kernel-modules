/*******************************************************************************
* @file    vl53lb_hip_double_reflection_filter.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_DOUBLE_REFLECTION_FILTER_H__
#define __VL53LB_HIP_DOUBLE_REFLECTION_FILTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_drf_maps.h"

int32_t vl53lb_hip_double_reflection_filter_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_double_reflection_filter_set_defaults(
	struct  vl53lb_hip_drf_algo   *palgo);

int32_t vl53lb_hip_double_reflection_filter_main(
	struct  vl53lb_hap_algo_input         *pdevice,
	struct  vl53lb_hip_drf_algo           *palgo);

#ifdef __cplusplus
}
#endif

#endif
