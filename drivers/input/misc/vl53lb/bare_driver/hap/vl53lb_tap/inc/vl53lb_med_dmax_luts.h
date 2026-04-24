/*******************************************************************************
* @file    vl53lb_med_dmax_luts.h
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

#ifndef __VL53LB_MED_DMAX_LUTS_H__
#define __VL53LB_MED_DMAX_LUTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DMAX_AMB_MODE_SEL__FMT_DARK \
	((uint32_t) 0U)

#define VL53LB_DMAX_AMB_MODE_SEL__FMT_AMBIENT \
	((uint32_t) 1U)

#define VL53LB_DMAX_AMB_MODE_SEL__HOST \
	((uint32_t) 2U)

#define VL53LB_DMAX_AMB_MODE_SEL__SYSTEM_MODEL \
	((uint32_t) 3U)

#define VL53LB_DMAX_AMB_SOURCE_SEL__EVENTS \
	((uint32_t) 0U)

#define VL53LB_DMAX_AMB_SOURCE_SEL__RATE \
	((uint32_t) 1U)

#ifdef __cplusplus
}
#endif

#endif
