/*******************************************************************************
* @file    vl53lb_confidence_target_filter_internal.h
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

#ifndef __VL53LB_CONFIDENCE_TARGET_FILTER_INTERNAL_H__
#define __VL53LB_CONFIDENCE_TARGET_FILTER_INTERNAL_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_confidence_target_filter_find_rhs_max(
	const uint32_t *phist,
	const int32_t rhs,
	const uint32_t search);

#ifdef __cplusplus
}
#endif

#endif
