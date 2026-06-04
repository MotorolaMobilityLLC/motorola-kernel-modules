/*******************************************************************************
* @file    vl53lb_hip_xmon_config.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_XMON_CONFIG_H__
#define __VL53LB_HIP_XMON_CONFIG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xmon_maps.h"

void vl53lb_hip_xmon_set_defaults(
	struct  vl53lb_hip_xmon_algo  *palgo);

int32_t vl53lb_hip_xmon_set_config(
	uint32_t                       distance_mode,
	struct  vl53lb_hip_xmon_algo  *palgo);

#ifdef __cplusplus
}
#endif

#endif
