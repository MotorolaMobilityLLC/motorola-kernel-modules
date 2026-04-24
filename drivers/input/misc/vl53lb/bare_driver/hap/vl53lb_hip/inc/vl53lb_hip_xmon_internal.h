/*******************************************************************************
* @file    vl53lb_hip_xmon_internal.h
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

#ifndef __VL53LB_HIP_XMON_INTERNAL_H__
#define __VL53LB_HIP_XMON_INTERNAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xmon_maps.h"

int32_t vl53lb_hip_xmon_set_config(
	uint32_t                       distance_mode,
	struct  vl53lb_hip_xmon_algo  *palgo);

uint32_t vl53lb_hip_xmon_calc_rate_per_spad(
	uint32_t events,
	uint32_t duration_us,
	uint32_t effective_spad_count,
	uint32_t rate_gain_corr_factor,
	uint32_t frac_bits);

#ifdef __cplusplus
}
#endif

#endif
