/*******************************************************************************
* @file    vl53lb_median_system_dmax.h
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

#ifndef __VL53LB_MEDIAN_SYSTEM_DMAX_H__
#define __VL53LB_MEDIAN_SYSTEM_DMAX_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_med_dmax_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_med_dmax_get_version(struct vl53lb_version *pversion);

int32_t vl53lb_med_dmax_set_defaults(
	struct  vl53lb_med_dmax_dev  *palgo);

int32_t vl53lb_median_system_dmax(
	struct  vl53lb_hap_algo_input          *pdevice,
	struct  vl53lb_med_dmax_dev            *palgo);

#ifdef __cplusplus
}
#endif

#endif
