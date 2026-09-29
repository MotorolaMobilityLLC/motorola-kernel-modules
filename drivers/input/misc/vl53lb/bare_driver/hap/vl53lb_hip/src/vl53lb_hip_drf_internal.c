/*******************************************************************************
* @file    vl53lb_hip_drf_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_drf_errors.h"
#include "vl53lb_hip_drf_version.h"
#include "vl53lb_hip_drf_internal.h"

void vl53lb_hip_drf_target_check(
	struct  vl53lb_hap_rng_target_data   *ptgt0,
	struct  vl53lb_hap_rng_target_data   *ptgt1,
	struct  vl53lb_hip_drf_algo          *palgo)
{

	struct vl53lb_hap_target_range_data  *prng0 = &(ptgt0->range);
	struct vl53lb_hap_target_range_data  *prng1 = &(ptgt1->range);

	struct vl53lb_hip_drf_cfg   *pcfg  = &(palgo->cfg);
	struct vl53lb_hip_drf_data  *pdata = &(palgo->data);

	memset(pdata, 0, sizeof(struct vl53lb_hip_drf_data));

	if ((prng0->median_range_mm < (int32_t)pcfg->drf_range_mm_thresh_lower) ||
		(prng0->median_range_mm > (int32_t)pcfg->drf_range_mm_thresh_upper)) {
		VL53LB_HAP_LOGD(
			"Skipping: Target0 range is outside valid range for detection");
		return;
	}

	if ((prng0->target_status < VL53LB_TARGET_STATUS__VALID) ||
		(prng1->target_status < VL53LB_TARGET_STATUS__VALID)) {
		VL53LB_HAP_LOGD(
			"Skipping: Target0 or Target1 is not valid");
		return;
	}

	if ((prng0->median_range_mm <= 0) ||
		(prng1->median_range_mm <= 0)) {
		VL53LB_HAP_LOGD(
			"Skipping: Target0 or Target1 median range is less than or equal to 0");
		return;
	}

	if (prng1->median_range_mm <= prng0->median_range_mm) {
		VL53LB_HAP_LOGD(
			"Skipping: Target1 median range is less than or equal to Target0 median range");
		return;
	}

	if (ptgt1->events.sig_events >= ptgt0->events.sig_events) {
		VL53LB_HAP_LOGD(
			"Skipping: Target1 signal events is greater than or equal to Target0 signal events");
		return;
	}

	if ((prng0->median_range_mm > 0) && (prng1->median_range_mm > 0)) {
		pdata->range_ratio =
			(uint32_t)VL53LB_DIV_64D64_64(
				(uint64_t)prng1->median_range_mm << 10U,
				(uint64_t)prng0->median_range_mm);
	}

	pdata->events_thresh =
		VL53LB_MUL_32X32_32(
			ptgt0->events.sig_events,
		    pcfg->drf_events_ratio_thresh_upper,
			16U);

	if ((pdata->range_ratio < pcfg->drf_range_ratio_thresh_lower) ||
		(pdata->range_ratio > pcfg->drf_range_ratio_thresh_upper)) {
		VL53LB_HAP_LOGD(
			"No Double reflection detected: range ratio = %u, events thresh = %u",
			pdata->range_ratio,
			pdata->events_thresh);
		return;
	}

	if (ptgt1->events.sig_events <= pdata->events_thresh) {
		VL53LB_HAP_LOGD(
			"Double reflection detected: range ratio = %u, events thresh = %u",
			pdata->range_ratio,
			pdata->events_thresh);
		pdata->status = 1U;
		prng1->target_status = VL53LB_TARGET_STATUS__INVALID_DBL_REFLECTION_FAIL;
	}
}
