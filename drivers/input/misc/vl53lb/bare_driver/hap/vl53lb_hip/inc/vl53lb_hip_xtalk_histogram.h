/*******************************************************************************
* @file    vl53lb_hip_xtalk_histogram.h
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

#ifndef __VL53LB_HIP_XTALK_HISTOGRAM_H__
#define __VL53LB_HIP_XTALK_HISTOGRAM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xtalk_hist_maps.h"

int32_t vl53lb_hip_xtalk_histogram_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_xtalk_histogram_clear(
	struct  vl53lb_hap_hist_data   *pip_hist,
	struct  vl53lb_hap_hist_data   *pxtalk_hist);

int32_t vl53lb_hip_xtalk_histogram_main(
	struct  vl53lb_hap_algo_input                *pdevice,
	struct  vl53lb_hap_hist_data                 *pip_hist,
	struct  vl53lb_hap_xtalk_shape_data          *pshape,
	struct  vl53lb_hip_xtalk_hist_algo           *palgo,
	struct  vl53lb_hap_hist_data                 *pxtalk_hist);

#ifdef __cplusplus
}
#endif

#endif
