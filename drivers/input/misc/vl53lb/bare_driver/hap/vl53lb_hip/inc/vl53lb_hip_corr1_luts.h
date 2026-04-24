/*******************************************************************************
* @file    vl53lb_hip_corr1_luts.h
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

#ifndef __VL53LB_HIP_CORR1_LUTS_H__
#define __VL53LB_HIP_CORR1_LUTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP_CORR1_PRESET_MODE__INVALID \
	((uint32_t) 0U)
#define VL53LB_HIP_CORR1_PRESET_MODE__DEFAULT \
	((uint32_t) 1U)
#define VL53LB_HIP_CORR1_PRESET_MODE__MIN_VALUE \
	((uint32_t) 2U)
#define VL53LB_HIP_CORR1_PRESET_MODE__ADAPTIVE \
	((uint32_t) 3U)
#define VL53LB_HIP_CORR1_FSM_STATE__WAITING_FOR_LEADING_EDGE \
	((int32_t) 255)
#define VL53LB_HIP_CORR1_FSM_STATE__FOUND_FALLING_EDGE \
	((int32_t) 254)
#define VL53LB_HIP_CORR1_EDGE_FINDER_MODE__LEGACY \
	((uint32_t) 0U)
#define VL53LB_HIP_CORR1_EDGE_FINDER_MODE__GEN1 \
	((uint32_t) 1U)
#define VL53LB_HIP_CORR1_EDGE_FINDER_MODE__GEN2 \
	((uint32_t) 2U)
#define VL53LB_HIP_CORR1_EDGE_FINDER_MODE__GEN3 \
	((uint32_t) 3U)

#ifdef __cplusplus
}
#endif

#endif
