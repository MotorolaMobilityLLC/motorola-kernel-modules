/*******************************************************************************
* @file    vl53lb_hip_double_reflection_filter.c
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
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_drf_errors.h"
#include "vl53lb_hip_drf_version.h"
#include "vl53lb_hip_drf_config.h"
#include "vl53lb_hip_drf_internal.h"
#include "vl53lb_hip_double_reflection_filter.h"

int32_t vl53lb_hip_double_reflection_filter_get_version(
	struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HIP_DRF_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_DBL_REFLECTION_FILTER_ID,
			VL53LB_HIP_DRF_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_HIP_DRF_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_DRF_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_DRF_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_DRF_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_double_reflection_filter_set_defaults(
	struct  vl53lb_hip_drf_algo   *palgo)
{

	int32_t status = VL53LB_HIP_DRF_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_DBL_REFLECTION_FILTER_ID,
			VL53LB_HIP_DRF_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	vl53lb_hip_drf_set_defaults(palgo);

	return status;
}

int32_t vl53lb_hip_double_reflection_filter_main(
	struct  vl53lb_hap_algo_input         *pdevice,
	struct  vl53lb_hip_drf_algo           *palgo)
{

	int32_t   status = VL53LB_HIP_DRF_NO_ERROR;
	uint32_t  no_of_targets = 0;
	uint32_t  i = 0;
	uint32_t  j = 0;

	struct vl53lb_hap_rng_targets_data  *ptgts = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_DBL_REFLECTION_FILTER_ID,
			VL53LB_HIP_DRF_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_DBL_REFLECTION_FILTER_ID,
			VL53LB_HIP_DRF_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	ptgts = &(pdevice->results.rtn_targets);

	no_of_targets =
		(ptgts->no_of_targets < VL53LB_DEF__MAX_TARGETS_PER_ZONE) ?
		ptgts->no_of_targets :
		VL53LB_DEF__MAX_TARGETS_PER_ZONE;

	if (no_of_targets < 2U) {
		VL53LB_HAP_LOGD(
			"Not enough valid targets to run filter: %u\n",
			no_of_targets);
		return status;
	}

	for (i = 0U; (i + 1U) < no_of_targets; i++) {
		for (j = (i + 1U); j < no_of_targets; j++) {
			vl53lb_hip_drf_target_check(
				&(ptgts->targets[i]),
				&(ptgts->targets[j]),
				palgo);
			vl53lb_hip_drf_target_check(
				&(ptgts->targets[j]),
				&(ptgts->targets[i]),
				palgo);
		}
	}

	return status;
}
