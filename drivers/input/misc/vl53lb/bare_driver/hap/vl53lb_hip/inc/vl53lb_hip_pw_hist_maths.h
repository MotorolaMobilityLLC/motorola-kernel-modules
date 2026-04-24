/*******************************************************************************
* @file    vl53lb_hip_pw_hist_maths.h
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

#ifndef _VL53LB_HIP_PW_HIST_MATHS_H_
#define _VL53LB_HIP_PW_HIST_MATHS_H_

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t vl53lb_hip_pw_hist_calc_median_phase(
	int32_t                         filta0,
	int32_t                         filta1,
	uint32_t                        median_bin);

#ifdef __cplusplus
}
#endif

#endif
