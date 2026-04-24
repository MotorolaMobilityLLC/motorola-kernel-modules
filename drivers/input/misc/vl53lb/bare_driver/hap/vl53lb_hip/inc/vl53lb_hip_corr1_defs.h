/*******************************************************************************
* @file    vl53lb_hip_corr1_defs.h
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

#ifndef __VL53LB_HIP_CORR1_DEFS_H__
#define __VL53LB_HIP_CORR1_DEFS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__HIP_CORR1_MAX_BINS \
	((uint32_t) VL53LB_DEF__HIP_HIST_MAX_BINS + VL53LB_DEF__CORR_FILTER_COEFFS_SIZE)
#define VL53LB_DEF__HIP_CORR1_CLOSEST_MAX_BINS \
	((uint32_t) 20U)

#ifdef __cplusplus
}
#endif

#endif
