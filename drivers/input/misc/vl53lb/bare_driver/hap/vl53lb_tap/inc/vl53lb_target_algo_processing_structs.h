/*******************************************************************************
* @file    vl53lb_target_algo_processing_structs.h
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

#ifndef __VL53LB_TARGET_ALGO_PROCESSING_STRUCTS_H__
#define __VL53LB_TARGET_ALGO_PROCESSING_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_med_dmax_maps.h"
#include "vl53lb_populate_results_structs.h"
#include "vl53lb_confidence_target_filter_structs.h"

#ifdef __cplusplus
extern "C"
{
#endif

struct vl53lb_target_algo_processing_versions {

	struct vl53lb_version tap_version;

	struct vl53lb_version dmax_version;

	struct vl53lb_version pop_results_version;

	struct vl53lb_version ctf_version;
};

struct vl53lb_target_algo_processing_dev {

	struct vl53lb_med_dmax_dev dmax_dev;

	struct vl53lb_populate_results_dev pop_results_dev;

	struct  vl53lb_confidence_target_filter_dev ctf_dev;

	uint32_t pop_preset;
};

#ifdef __cplusplus
}
#endif
#endif
