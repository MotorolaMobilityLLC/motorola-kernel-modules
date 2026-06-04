/*******************************************************************************
* @file    vl53lb_hip_xmon_config.c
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
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xmon_errors.h"
#include "vl53lb_hip_xmon_config.h"

void vl53lb_hip_xmon_set_defaults(
	struct  vl53lb_hip_xmon_algo  *palgo)
{

	palgo->cfg.cal_rate_margin_scaler      =    6144U;

	palgo->cfg.cal_rate_margin_mcps_per_spad = (0U << 14U);

	palgo->cfg.xmon_valid_mcps_per_spad_upper =  4096U;

	palgo->cfg.xmon_change_max_samples = 1U;

	palgo->cfg.xmon_change_confidence_thresh_upper = (3U << 4U);
	palgo->cfg.xmon_change_confidence_thresh_lower = (4U << 4U);

	(void)vl53lb_hip_xmon_set_config(
			VL53LB_DISTANCE_MODE__LONG,
			palgo);
}

int32_t vl53lb_hip_xmon_set_config(
	uint32_t                       distance_mode,
	struct  vl53lb_hip_xmon_algo  *palgo)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	switch (distance_mode) {

	case VL53LB_DISTANCE_MODE__SHORT:
		palgo->cfg.xmon_rate_gain_corr_factor = 4096U;

		break;

	case VL53LB_DISTANCE_MODE__MEDIUM:
		palgo->cfg.xmon_rate_gain_corr_factor = 4096U;

		break;

	case VL53LB_DISTANCE_MODE__LONG:
		palgo->cfg.xmon_rate_gain_corr_factor = 4096U;

		break;

	case VL53LB_DISTANCE_MODE__EXTENDED:
		palgo->cfg.xmon_rate_gain_corr_factor = 4096U;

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
