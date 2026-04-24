/*******************************************************************************
* @file    vl53lb_med_dmax_defs.h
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

#ifndef __VL53LB_MED_DMAX_DEFS_H__
#define __VL53LB_MED_DMAX_DEFS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__DSS__MPX_COUNT \
	((uint32_t) 9U)

#define VL53LB_DEF__DSS__SPAD_COUNT_PER_MPX \
	((uint32_t) 16U)
#define VL53LB_DEF__DSS__1X_MAX_SPAD_COUNT_PER_MPX \
	((uint32_t) 12U)
#define VL53LB_DEF__DSS__5X_MAX_SPAD_COUNT_PER_MPX \
	((uint32_t) 4U)
#define VL53LB_DEF__DSS__EFFECTIVE_SPAD_COUNT__FRAC_BITS \
	((uint32_t) 8U)
#define VL53LB_DEF__TDITHER_MAX__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__TDITHER_MAX__MAX \
	((uint32_t) 127U)
#define VL53LB_DEF__DMAX_RANGE_SCALER \
	((uint32_t) 750U)
#define VL53LB_DEF__DMAX_SIG_EVENTS__MAX \
	((uint32_t) 268435455U)
#define VL53LB_DEF__DMAX_AMB_EVENTS__MAX \
	((uint32_t) 33554431U)
#define VL53LB_DEF__DMAX_DCR_EVENTS__MAX \
	((uint32_t) 33554431U)
#define VL53LB_DEF__AMB_DMAX_MM__MAX \
	((uint32_t) 65535U)
#define VL53LB_DEF__WRAP_DMAX_MM__MAX \
	((uint32_t) 8191U)

#ifdef __cplusplus
}
#endif

#endif
