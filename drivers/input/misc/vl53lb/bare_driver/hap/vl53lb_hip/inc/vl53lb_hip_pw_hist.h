/*******************************************************************************
* @file    vl53lb_hip_pw_hist.h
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

#ifndef _VL53LB_HIP_PW_HIST_H_
#define _VL53LB_HIP_PW_HIST_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_pw_hist_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_hip_pw_hist_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_pw_hist_main(
	struct  vl53lb_hap_algo_input       *pdevice,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_hist_data        *pxtalk,
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork);

#ifdef __cplusplus
}
#endif

#endif
