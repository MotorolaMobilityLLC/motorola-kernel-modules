/*******************************************************************************
* @file    vl53lb_populate_results_structs.h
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

#ifndef __VL53LB_POPULATE_RESULTS_STRUCTS_H__
#define __VL53LB_POPULATE_RESULTS_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_luts.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_populate_results_dev {

	int32_t		median_range_mm_max;

	int32_t		median_range_mm_min;

	uint32_t	sigma_coef;

	int32_t		tmp0;

	uint32_t	status_array[VL53LB_TARGET_NB_STATUS];

	uint32_t	preset;

	uint32_t	clip_negative_flag;
};

#ifdef __cplusplus
}
#endif

#endif
