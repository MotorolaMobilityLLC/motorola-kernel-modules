/*******************************************************************************
* @file    vl53lb_hip_drf_config.c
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

#include "vl53lb_hip_drf_errors.h"
#include "vl53lb_hip_drf_config.h"

void vl53lb_hip_drf_set_defaults(
	struct  vl53lb_hip_drf_algo   *palgo)
{

	palgo->cfg.drf_range_mm_thresh_lower    = 200U;
	palgo->cfg.drf_range_mm_thresh_upper    = 6000U;

	palgo->cfg.drf_range_ratio_thresh_lower  = 1843U;
	palgo->cfg.drf_range_ratio_thresh_upper  = 2458U;

	palgo->cfg.drf_events_ratio_thresh_upper = 1638U;
}
