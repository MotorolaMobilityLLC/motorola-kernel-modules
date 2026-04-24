/*******************************************************************************
* @file    vl53lb_target_algo_processing.h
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

#ifndef __VL53LB_TARGET_ALGO_PROCESSING_H__
#define __VL53LB_TARGET_ALGO_PROCESSING_H__

#include "vl53lb_target_algo_processing_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_results_data.h"

#ifdef __cplusplus
extern "C"
{
#endif

int32_t vl53lb_target_algo_processing_init(
		struct vl53lb_target_algo_processing_dev *palgo);

int32_t vl53lb_target_algo_processing_version(
		struct vl53lb_target_algo_processing_versions *pversion);

int32_t vl53lb_target_algo_processing_config(
		struct vl53lb_hap_algo_input *pdevice,
		struct vl53lb_target_algo_processing_dev *palgo);

int32_t vl53lb_target_algo_processing(
		struct vl53lb_hap_algo_input *pdevice,
		struct vl53lb_target_algo_processing_dev *palgo,
		struct vl53lb_results_data *presults);

#ifdef __cplusplus
}
#endif

#endif
