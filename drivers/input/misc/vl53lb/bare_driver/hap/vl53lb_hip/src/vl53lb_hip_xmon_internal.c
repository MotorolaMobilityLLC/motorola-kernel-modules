/*******************************************************************************
* @file    vl53lb_hip_xmon_internal.c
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

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xmon_errors.h"
#include "vl53lb_hip_xmon_internal.h"

int32_t vl53lb_hip_xmon_set_config(
	uint32_t                       distance_mode,
	struct  vl53lb_hip_xmon_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	switch (distance_mode) {

	case VL53LB_DISTANCE_MODE__SHORT:
		palgo->cfg.rate_gain_corr_factor = 4096U;

		break;

	case VL53LB_DISTANCE_MODE__MEDIUM:
		palgo->cfg.rate_gain_corr_factor = 4096U;

		break;

	case VL53LB_DISTANCE_MODE__LONG:
		palgo->cfg.rate_gain_corr_factor = 4096U;

		break;

	case VL53LB_DISTANCE_MODE__EXTENDED:
		palgo->cfg.rate_gain_corr_factor = 4096U;

		break;

	default:
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_MONITOR_ID,
			VL53LB_HIP_XMON_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_INVALID_DISTANCE_MODE,
			(uint8_t)3U);
		break;
	}

	return status;
}

uint32_t vl53lb_hip_xmon_calc_rate_per_spad(
	uint32_t events,
	uint32_t duration_us,
	uint32_t effective_spad_count,
	uint32_t rate_gain_corr_factor,
	uint32_t frac_bits)
{

	uint32_t rate_mcps = 0U;
	uint32_t rate_mcps_scaled = 0U;
	uint32_t rate_mcps_per_spad = 0U;

	rate_mcps =
		vl53lb_hip_maths_rate_mcps_24bit(
			events,
			duration_us,
			frac_bits);

	rate_mcps_scaled =
		VL53LB_MUL_32X32_32(
			rate_mcps,
			rate_gain_corr_factor,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	if (rate_mcps_scaled > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_scaled = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate MCPS above max, clamped to max\n");
	}

	rate_mcps_per_spad =
		vl53lb_hip_maths_rate_mcps_per_spad(
			rate_mcps_scaled,
			effective_spad_count);

	if (rate_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_per_spad = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate MCPS per SPAD above max, clamped to max\n");
	}

	return rate_mcps_per_spad;
}
