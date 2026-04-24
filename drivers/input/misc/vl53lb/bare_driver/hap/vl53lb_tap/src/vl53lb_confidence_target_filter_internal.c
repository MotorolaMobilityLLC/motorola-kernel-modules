/*******************************************************************************
* @file    vl53lb_confidence_target_filter_internal.c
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

#include "vl53lb_maths.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_confidence_target_filter_errors.h"
#include "vl53lb_confidence_target_filter_defs.h"
#include "vl53lb_confidence_target_filter_internal.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_confidence_target_filter_find_rhs_max(
	const uint32_t *phist,
	const int32_t rhs, const uint32_t search)
{
	int32_t start;
	int32_t end;
	int32_t i;
	int32_t idx;

	start = rhs - (int32_t)search;
	end = rhs + (int32_t)search;
	if (start < 0) {
		start = 0;
		VL53LB_HAP_LOGD(
			"RHS search start index is negative, set to 0\n");
	}
	if (end >= (int32_t)VL53LB_DEF__RTN_HIST_MAX_BINS) {
		end = (int32_t)VL53LB_DEF__RTN_HIST_MAX_BINS - 1;
		VL53LB_HAP_LOGD(
			"RHS search end index is above max, set to max\n");
	}
	idx = start;
	for (i = (start + 1); i <= end; ++i) {
		if (phist[i] > phist[idx]) {
			idx = i;
			VL53LB_HAP_LOGD(
				"RHS max found index %d with value %u\n",
				idx, phist[i]);
		}
		VL53LB_HAP_LOGD(
			"RHS search index %d with value %u\n", i, phist[i]);
	}
	return idx;
}
