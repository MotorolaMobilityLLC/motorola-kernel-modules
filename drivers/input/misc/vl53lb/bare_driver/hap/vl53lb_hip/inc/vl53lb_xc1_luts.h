/*******************************************************************************
* @file    vl53lb_xc1_luts.h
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

#ifndef __VL53LB_XC1_LUTS_H__
#define __VL53LB_XC1_LUTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_XTALK_CAL_MODE__INVALID \
	((uint32_t) 0U)

#define VL53LB_XTALK_CAL_MODE__RATE_ONLY \
	((uint32_t) 1U)

#define VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE \
	((uint32_t) 2U)

#define VL53LB_XTALK_CAL_STATUS__INVALID \
	((uint32_t) 0U)

#define VL53LB_XTALK_CAL_STATUS__INITIALISED \
	((uint32_t) 1U)

#define VL53LB_XTALK_CAL_STATUS__UPDATE_SKIP \
	((uint32_t) 2U)

#define VL53LB_XTALK_CAL_STATUS__UPDATE_VALID \
	((uint32_t) 3U)

#define VL53LB_XTALK_CAL_STATUS__UPDATE_INVALID \
	((uint32_t) 4U)

#define VL53LB_XTALK_CAL_STATUS__CAL_COMPLETE \
	((uint32_t) 5U)

#define VL53LB_XTALK_CAL_STATUS__CAL_FAILED \
	((uint32_t) 6U)

#define VL53LB_XTALK_RNG_STATUS__INVALID \
	((uint32_t) 0U)

#define VL53LB_XTALK_RNG_STATUS__INITIALISED \
	((uint32_t) 1U)

#define VL53LB_XTALK_RNG_STATUS__VALID \
	((uint32_t) 2U)

#define VL53LB_XTALK_RNG_STATUS__STREAM_COUNT_SKIP \
	((uint32_t) 3U)

#define VL53LB_XTALK_RNG_STATUS__MEDIAN_RANGE_SNR_FAIL \
	((uint32_t) 4U)

#define VL53LB_XTALK_RNG_STATUS__MEDIAN_RANGE_TOL_FAIL \
	((uint32_t) 5U)

#define VL53LB_XTALK_BUFFER_DATA_EN__NONE \
	((uint32_t) 0U)

#define VL53LB_XTALK_BUFFER_DATA_EN__RATE \
	((uint32_t) 1U)

#define VL53LB_XTALK_BUFFER_DATA_EN__MONITOR \
	((uint32_t) 2U)

#define VL53LB_XTALK_BUFFER_DATA_EN__SHAPE \
	((uint32_t) 4U)

#define VL53LB_XTALK_BUFFER_DATA_EN__ALL \
	((uint32_t) 7U)

#define VL53LB_XTALK_BUFFER_DATA_EN__RATE_AND_SHAPE \
	((uint32_t) 5U)

#ifdef __cplusplus
}
#endif

#endif
