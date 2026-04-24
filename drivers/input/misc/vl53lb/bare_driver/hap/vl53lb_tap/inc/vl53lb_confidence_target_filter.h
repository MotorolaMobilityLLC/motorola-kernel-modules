/*******************************************************************************
* @file    vl53lb_confidence_target_filter.h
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

#ifndef __VL53LB_CONFIDENCE_TARGET_FILTER_H__
#define __VL53LB_CONFIDENCE_TARGET_FILTER_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_confidence_target_filter_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_confidence_target_filter_get_version(struct vl53lb_version *pversion);

int32_t vl53lb_confidence_target_filter_set_defaults(
	struct  vl53lb_confidence_target_filter_dev  *palgo);

int32_t vl53lb_confidence_target_filter_set_config(
	struct  vl53lb_confidence_target_filter_dev  *palgo,
	struct vl53lb_hap_algo_input *pinput);

int32_t vl53lb_confidence_target_filter(
	struct vl53lb_hap_algo_input			*pdevice,
	struct vl53lb_confidence_target_filter_dev	*palgo);

#ifdef __cplusplus
}
#endif

#endif
