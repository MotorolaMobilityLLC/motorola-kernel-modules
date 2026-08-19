/*******************************************************************************
* @file    vl53lb_hip_corr1_errors.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_CORR1_ERRORS_H__
#define __VL53LB_HIP_CORR1_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP_CORR1_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HIP_CORR1_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_HIP_CORR1_FUNC_ID__GET_VERSION \
	((uint8_t) 1U)
#define VL53LB_HIP_CORR1_FUNC_ID__SET_CONFIG \
	((uint8_t) 2U)
#define VL53LB_HIP_CORR1_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 3U)
#define VL53LB_HIP_CORR1_FUNC_ID__SHAPE_INIT \
	((uint8_t) 4U)
#define VL53LB_HIP_CORR1_FUNC_ID__START_RNG_INIT \
	((uint8_t) 5U)
#define VL53LB_HIP_CORR1_FUNC_ID__MIN_VALUE \
	((uint8_t) 6U)
#define VL53LB_HIP_CORR1_FUNC_ID__XTALK_PULSE \
	((uint8_t) 7U)
#define VL53LB_HIP_CORR1_FUNC_ID__XTALK_EDGE \
	((uint8_t) 8U)
#define VL53LB_HIP_CORR1_FUNC_ID__PEAK_INIT \
	((uint8_t) 9U)
#define VL53LB_HIP_CORR1_FUNC_ID__PEAK_FINDER \
	((uint8_t) 10U)
#define VL53LB_HIP_CORR1_FUNC_ID__PEAK_SUBTRACT \
	((uint8_t) 11U)
#define VL53LB_HIP_CORR1_FUNC_ID__PEAK_FINI \
	((uint8_t) 12U)
#define VL53LB_HIP_CORR1_FUNC_ID__SAVE_TARGET \
	((uint8_t) 13U)
#define VL53LB_HIP_CORR1_FUNC_ID__CLEAR_DEBUG \
	((uint8_t) 14U)
#define VL53LB_HIP_CORR1_FUNC_ID__SAVE_DEBUG \
	((uint8_t) 15U)
#define VL53LB_HIP_CORR1_FUNC_ID__MAIN \
	((uint8_t) 16U)

#define VL53LB_HIP_CORR1_ERROR_HIST_NO_OF_BINS_INVALID \
	((uint8_t) 128U)

#define VL53LB_HIP_CORR1_ERROR_XTALK_NO_OF_BINS_INVALID \
	((uint8_t) 129U)

#ifdef __cplusplus
}
#endif

#endif
