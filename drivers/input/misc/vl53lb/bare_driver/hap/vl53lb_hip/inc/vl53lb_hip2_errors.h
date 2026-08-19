/*******************************************************************************
* @file    vl53lb_hip2_errors.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP2_ERRORS_H__
#define __VL53LB_HIP2_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP2_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HIP2_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_HIP2_FUNC_ID__SET_INPUT \
	((uint8_t) 1U)
#define VL53LB_HIP2_FUNC_ID__SET_CONFIG \
	((uint8_t) 2U)
#define VL53LB_HIP2_FUNC_ID__ADAPTIVE_INIT_BUF \
	((uint8_t) 3U)
#define VL53LB_HIP2_FUNC_ID__ADAPTIVE_ENCODE_BUF \
	((uint8_t) 4U)
#define VL53LB_HIP2_FUNC_ID__ADAPTIVE_DECODE_BUF \
	((uint8_t) 5U)
#define VL53LB_HIP2_FUNC_ID__SET_XTALK_CAL_RATE \
	((uint8_t) 6U)
#define VL53LB_HIP2_FUNC_ID__SET_XTALK_CAL_SHAPE \
	((uint8_t) 7U)
#define VL53LB_HIP2_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 8U)
#define VL53LB_HIP2_FUNC_ID__SET_TUNING \
	((uint8_t) 9U)
#define VL53LB_HIP2_FUNC_ID__SET_HIST_MODE \
	((uint8_t) 10U)
#define VL53LB_HIP2_FUNC_ID__SET_HIST_CORR_MODE \
	((uint8_t) 11U)
#define VL53LB_HIP2_FUNC_ID__SET_XTALK_CORR_MODE \
	((uint8_t) 12U)
#define VL53LB_HIP2_FUNC_ID__SET_DISTANCE_MODE \
	((uint8_t) 13U)
#define VL53LB_HIP2_FUNC_ID__GET_VERSION \
	((uint8_t) 14U)
#define VL53LB_HIP2_FUNC_ID__START_RNG_INIT \
	((uint8_t) 15U)
#define VL53LB_HIP2_FUNC_ID__INIT \
	((uint8_t) 16U)
#define VL53LB_HIP2_FUNC_ID__BASE \
	((uint8_t) 17U)
#define VL53LB_HIP2_FUNC_ID__MAIN \
	((uint8_t) 18U)
#define VL53LB_HIP2_FUNC_ID__FINI \
	((uint8_t) 19U)
#define VL53LB_HIP2_FUNC_ID__CHECK_INPUT \
	((uint8_t) 20U)

#define VL53LB_HIP2_ERROR_HIST_NO_OF_BINS_INVALID \
	((uint8_t) 128U)

#define VL53LB_HIP2_ERROR_XTALK_NO_OF_BINS_INVALID \
	((uint8_t) 129U)

#define VL53LB_HIP2_ERROR_START_WINDOW_NOT_LT_SEARCH \
	((uint8_t) 130U)

#define VL53LB_HIP2_ERROR_END_WINDOW_NOT_GT_SEARCH \
	((uint8_t) 131U)

#ifdef __cplusplus
}
#endif

#endif
