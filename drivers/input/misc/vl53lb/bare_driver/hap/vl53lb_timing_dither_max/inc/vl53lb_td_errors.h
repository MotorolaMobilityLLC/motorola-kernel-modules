/*******************************************************************************
* @file    vl53lb_td_errors.h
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

#ifndef __VL53LB_TD_ERRORS_H__
#define __VL53LB_TD_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_TD_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_TD_FUNC_ID__INVALID \
	((uint8_t) 0)
#define VL53LB_TD_FUNC_ID__SET_CFG \
	((uint8_t) 1)
#define VL53LB_TD_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 2)
#define VL53LB_TD_FUNC_ID__SET_INPUT \
	((uint8_t) 3)
#define VL53LB_TD_FUNC_ID__VERSION \
	((uint8_t) 4)
#define VL53LB_TD_FUNC_ID__INIT \
	((uint8_t) 5)
#define VL53LB_TD_FUNC_ID__MAIN \
	((uint8_t) 6)
#define VL53LB_TD_FUNC_ID__CHECK_INPUT \
	((uint8_t) 7)
#define VL53LB_TD_FUNC_ID__CALC_TIMING \
	((uint8_t) 8)
#define VL53LB_TD_FUNC_ID__CALC_BIN_WIDTH \
	((uint8_t) 9)
#define VL53LB_TD_FUNC_ID__CALC_WRAP_DISTANCE \
	((uint8_t) 10)
#define VL53LB_TD_FUNC_ID__CALC_CAL_RATE_SCALER \
	((uint8_t) 11)
#define VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_SCALER \
	((uint8_t) 12)
#define VL53LB_TD_FUNC_ID__SET_CAL_RATE \
	((uint8_t) 13)
#define VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_1M \
	((uint8_t) 14)
#define VL53LB_TD_FUNC_ID__CALC_TDITHER_MAX \
	((uint8_t) 15)
#define VL53LB_TD_INVALID_DEVICE_CFG_PARM \
	((uint8_t) 128)
#define VL53LB_TD_INVALID_DEVICE_CAL_PARM \
	((uint8_t) 129)
#define VL53LB_TD_INVALID_DEVICE_RESULTS_PARM \
	((uint8_t) 130)
#define VL53LB_TD_INVALID_ALGO_CFG_PARM \
	((uint8_t) 131)
#define VL53LB_TD_INVALID_ALGO_CAL_PARM \
	((uint8_t) 132)
#define VL53LB_TD_INVALID_ALGO_INPUT_PARM \
	((uint8_t) 133)

#ifdef __cplusplus
}
#endif

#endif
