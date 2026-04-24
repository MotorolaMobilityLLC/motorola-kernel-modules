/*******************************************************************************
* @file    vl53lb_populate_results_internal.c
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
#include "vl53lb_populate_results_errors.h"
#include "vl53lb_populate_results_defs.h"
#include "vl53lb_populate_results_internal.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_hap_common_luts.h"

int32_t vl53lb_pop_results_3sigma(
	const int32_t median_sigma_mm,
	const int32_t median_range_mm,
	struct vl53lb_populate_results_dev *palgo)
{

	int32_t status = VL53LB_POPULATE_RESULTS_NO_ERROR;

	if (palgo->sigma_coef > VL53LB_POPULATE_RESULTS_MAX_SIGMA_COEF) {
		VL53LB_HAP_LOGE("sigma_coef %u is larger than max %u\n",
			palgo->sigma_coef,
			VL53LB_POPULATE_RESULTS_MAX_SIGMA_COEF);
		status = vl53lb_hap_error_handler(
			VL53LB_POPULATE_RESULTS_ID,
			VL53LB_POPULATE_RESULTS_FUNC_ID__3_SIGMA,
			VL53LB_POPULATE_RESULTS_SIGMA_COEF_OUT_OF_RANGE,
			0);
		return status;
	}

	palgo->tmp0 = ((int32_t)palgo->sigma_coef * median_sigma_mm);
	palgo->tmp0 = palgo->tmp0 >> 8U;

	palgo->median_range_mm_max = median_range_mm + palgo->tmp0;
	VL53LB_HAP_LOGD(
		"med_rng_mm_max: %d med_rng_mm: %d, med_sig_mm: %d, diff: %d\n",
		palgo->median_range_mm_max,
		median_range_mm, median_sigma_mm, palgo->tmp0);

	palgo->median_range_mm_min = median_range_mm - palgo->tmp0;
	VL53LB_HAP_LOGD(
		"med_rng_mm_min: %d med_rng_mm: %d, med_sig_mm: %d, diff: %d\n",
		palgo->median_range_mm_min,
		median_range_mm, median_sigma_mm, palgo->tmp0);

	return status;
}
