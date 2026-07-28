/*******************************************************************************
* @file    vl53lb_hip_pw_hist_defs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics.
* All rights reserved.
*
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_PW_HIST_DEFS_H__
#define __VL53LB_HIP_PW_HIST_DEFS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__HIP_PW_HIST_MAX_BINS \
	((int32_t) VL53LB_DEF__HIP_HIST_MAX_BINS + 8)
#define VL53LB_DEF__HIP_PW_HIST_MAX_WINDOW_IDX \
	((int32_t) VL53LB_DEF__HIP_PW_HIST_MAX_BINS - 1)
#define VL53LB_DEF__HIP_PW_HIST_MAX_SEARCH_IDX \
	((int32_t) VL53LB_DEF__HIP_HIST_MAX_BINS - 1)

#ifdef __cplusplus
}
#endif

#endif