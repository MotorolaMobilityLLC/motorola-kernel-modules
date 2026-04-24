/*******************************************************************************
* @file    vl53lb_timing_dither_max.h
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

#ifndef __VL53LB_TIMING_DITHER_MAX_H__
#define __VL53LB_TIMING_DITHER_MAX_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_td_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_td_get_version(
	struct vl53lb_version *pversion);

int32_t vl53lb_td_set_defaults(
		struct  vl53lb_td_dev_t  *palgo);

int32_t vl53lb_timing_dither_max(
	uint32_t                        timing__req_tint_us,
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_td_dev_t        *palgo);

#ifdef __cplusplus
}
#endif

#endif
