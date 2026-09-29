/*******************************************************************************
* @file    vl53lb_xc1_errors.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_XC1_ERRORS_H_
#define VL53LB_XC1_ERRORS_H_

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_XC1_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_XC1_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_XC1_FUNC_ID__SET_CFG \
	((uint8_t) 1U)
#define VL53LB_XC1_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 2U)
#define VL53LB_XC1_FUNC_ID__SET_MODE \
	((uint8_t) 3U)
#define VL53LB_XC1_FUNC_ID__SET_INPUT \
	((uint8_t) 4U)
#define VL53LB_XC1_FUNC_ID__SET_MIN_VALID_SAMPLES \
	((uint8_t) 5U)
#define VL53LB_XC1_FUNC_ID__SET_XTALK_MARGIN \
	((uint8_t) 6U)
#define VL53LB_XC1_FUNC_ID__GET_VERSION \
	((uint8_t) 7U)
#define VL53LB_XC1_FUNC_ID__INIT \
	((uint8_t) 8U)
#define VL53LB_XC1_FUNC_ID__UPDATE \
	((uint8_t) 9U)
#define VL53LB_XC1_FUNC_ID__FINI \
	((uint8_t) 10U)
#define VL53LB_XC1_FUNC_ID__MONITOR_UPDATE \
	((uint8_t) 11U)
#define VL53LB_XC1_FUNC_ID__MONITOR_FINI \
	((uint8_t) 12U)
#define VL53LB_XC1_FUNC_ID__LUT \
	((uint8_t) 13U)
#define VL53LB_XC1_FUNC_ID__COPY \
	((uint8_t) 14U)
#define VL53LB_XC1_FUNC_ID__CHAR_ENCODE_BUF \
	((uint8_t) 15U)
#define VL53LB_XC1_FUNC_ID__CHAR_DECODE_BUF \
	((uint8_t) 16U)
#define VL53LB_XC1_FUNC_ID__CAL_ENCODE_BUF \
	((uint8_t) 17U)
#define VL53LB_XC1_FUNC_ID__CAL_DECODE_BUF \
	((uint8_t) 18U)
#define VL53LB_XC1_FUNC_ID__CHECK_INPUT \
	((uint8_t) 19U)
#define VL53LB_XC1_FUNC_ID__CHECK_DEVICE_CFG \
	((uint8_t) 20U)
#define VL53LB_XC1_FUNC_ID__CHECK_DEVICE_INPUT \
	((uint8_t) 21U)
#define VL53LB_XC1_FUNC_ID__CHECK_ALGO_CFG \
	((uint8_t) 22U)
#define VL53LB_XC1_FUNC_ID__CHECK_ALGO_INPUT \
	((uint8_t) 23U)
#define VL53LB_XC1_FUNC_ID__CALC_MONITOR_STATS \
	((uint8_t) 24U)
#define VL53LB_XC1_FUNC_ID__CALC_RANGE_MEANS \
	((uint8_t) 25U)
#define VL53LB_XC1_FUNC_ID__CALC_HIST_MEANS \
	((uint8_t) 26U)
#define VL53LB_XC1_FUNC_ID__CALC_RATE \
	((uint8_t) 27U)
#define VL53LB_XC1_ERROR_HIST_NO_OF_BINS_IS_ZERO \
	((uint8_t) 128U)
#define VL53LB_XC1_ERROR_SHAPE_NO_OF_BINS_IS_ZERO \
	((uint8_t) 129U)
#define VL53LB_XC1_CHECK_GROUP_DEVICE_RESULTS_OFF \
	((uint8_t) 10U)
#define VL53LB_XC1_CHECK_GROUP_DEVICE_CFG_OFF \
	((uint8_t) 20U)
#define VL53LB_XC1_CHECK_GROUP_ALGO_CFG_OFF \
	((uint8_t) 30U)
#define VL53LB_XC1_CHECK_GROUP_ALGO_INPUT_OFF \
	((uint8_t) 40U)
#define VL53LB_XC1_CHECK_GROUP_ALGO_TIMING_OFF \
	((uint8_t) 50U)

#ifdef __cplusplus
}
#endif

#endif
