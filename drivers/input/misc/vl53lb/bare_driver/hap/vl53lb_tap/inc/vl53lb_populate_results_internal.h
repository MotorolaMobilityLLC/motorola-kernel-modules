/*******************************************************************************
* @file    vl53lb_populate_results_internal.h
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

#ifndef __VL53LB_POPULATE_RESULTS_INTERNAL_H__
#define __VL53LB_POPULATE_RESULTS_INTERNAL_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_populate_results_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_pop_results_3sigma(
	const int32_t median_sigma_mm,
	const int32_t median_range_mm,
	struct vl53lb_populate_results_dev *palgo);

#ifdef __cplusplus
}
#endif

#endif
