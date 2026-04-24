/*******************************************************************************
* @file    vl53lb_td_defs.h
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

#ifndef __VL53LB_TD_DEFS_H__
#define __VL53LB_TD_DEFS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__TD_AMB_CORRECTION_FACTOR \
	((uint32_t) 3891)

#define VL53LB_DEF__TD_SNR_SAFETY_MARGIN_FACTOR \
	((uint32_t) 3891)
#define VL53LB_DEF__TD_DISTANCE_MM_PER_US_VACUUM \
	((uint32_t) 149896)
#define VL53LB_DEF__TD_DISTANCE_MM_PER_US_AIR \
	((uint32_t) 149852)
#define VL53LB_DEF__TDITHER_MAX__MIN \
	((uint32_t) 0)
#define VL53LB_DEF__TDITHER_MAX__MAX \
	((uint32_t) 127)

#ifdef __cplusplus
}
#endif

#endif
