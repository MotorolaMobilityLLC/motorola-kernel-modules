/*******************************************************************************
* @file    vl53lb_populate_results.h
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

#ifndef __VL53LB_POPULATE_RESULTS_H__
#define __VL53LB_POPULATE_RESULTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_populate_results_structs.h"
#include "vl53lb_results_data.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_populate_results_get_version(struct vl53lb_version *pversion);

int32_t vl53lb_populate_results_set_defaults(
	struct vl53lb_populate_results_dev  *palgo);

int32_t vl53lb_populate_results_set_preset(
	struct  vl53lb_populate_results_dev  *palgo,
	uint32_t preset);

int32_t vl53lb_populate_results(
	struct vl53lb_hap_algo_input		*pdevice,
	struct vl53lb_populate_results_dev	*palgo,
	struct vl53lb_results_data		*presults);

#ifdef __cplusplus
}
#endif

#endif
