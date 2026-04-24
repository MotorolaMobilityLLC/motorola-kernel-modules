/*******************************************************************************
* @file    vl53lb_hip_xtalk_correction.h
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

#ifndef __VL53LB_HIP_XTALK_CORRECTION_H__
#define __VL53LB_HIP_XTALK_CORRECTION_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_maps.h"

int32_t vl53lb_hip_xtalk_correction_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_xtalk_correction_main(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist_ip,
	struct  vl53lb_hap_hist_data      *pxtalk,
	struct  vl53lb_hap_hist_data      *phist_op);

#ifdef __cplusplus
}
#endif

#endif
