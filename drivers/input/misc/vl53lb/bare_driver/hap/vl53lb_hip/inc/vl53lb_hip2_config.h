/*******************************************************************************
* @file    vl53lb_hip2_config.h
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

#ifndef _VL53LB_HIP2_CONFIG_H_
#define _VL53LB_HIP2_CONFIG_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip2_maps.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_hip2_set_defaults(
	struct  vl53lb_hip2_algo    *palgo,
	struct  vl53lb_xc1_algo     *pcal);

int32_t vl53lb_hip2_set_config(
	uint32_t                     distance_mode,
	struct  vl53lb_hip2_algo    *palgo,
	struct  vl53lb_xc1_algo     *pcal);

#ifdef __cplusplus
}
#endif

#endif
