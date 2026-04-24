/*******************************************************************************
* @file    vl53lb_med_dmax_errors.h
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

#ifndef __VL53LB_MED_DMAX_ERRORS_H__
#define __VL53LB_MED_DMAX_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_MED_DMAX_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_MED_DMAX_INVALID_APERTURE_RTN \
	((int8_t) 127)

#define VL53LB_MED_DMAX_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_MED_DMAX_FUNC_ID__SET_CFG \
	((uint8_t) 1U)
#define VL53LB_MED_DMAX_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 2U)
#define VL53LB_MED_DMAX_FUNC_ID__SET_INPUT \
	((uint8_t) 3U)
#define VL53LB_MED_DMAX_FUNC_ID__INIT \
	((uint8_t) 4U)
#define VL53LB_MED_DMAX_FUNC_ID__MAIN \
	((uint8_t) 5U)
#define VL53LB_MED_DMAX_FUNC_ID__WRAP_DMAX \
	((uint8_t) 6U)
#define VL53LB_MED_DMAX_FUNC_ID__DSS \
	((uint8_t) 7U)
#define VL53LB_MED_DMAX_FUNC_ID__CALC_AMB_RATE \
	((uint8_t) 8U)
#define VL53LB_MED_DMAX_FUNC_ID__CAL_RATE_SCALER \
	((uint8_t) 9U)
#define VL53LB_MED_DMAX_FUNC_ID__SIG_EVENTS_SCALER \
	((uint8_t) 10U)
#define VL53LB_MED_DMAX_FUNC_ID__SIG_EVENTS_1M \
	((uint8_t) 11U)
#define VL53LB_MED_DMAX_FUNC_ID__AMB_EVENTS_SCALER \
	((uint8_t) 12U)
#define VL53LB_MED_DMAX_FUNC_ID__AMB_EVENTS \
	((uint8_t) 13U)
#define VL53LB_MED_DMAX_FUNC_ID__DCR_EVENTS_SCALER \
	((uint8_t) 14U)
#define VL53LB_MED_DMAX_FUNC_ID__DCR_EVENTS \
	((uint8_t) 15U)
#define VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX \
	((uint8_t) 16U)
#define VL53LB_MED_DMAX_FUNC_ID__SYSTEM_DMAX \
	((uint8_t) 17U)
#define VL53LB_MED_DMAX_FUNC_ID__VERSION \
	((uint8_t) 18U)
#define VL53LB_MED_DMAX_FUNC_ID__DSS_EFFECTIVE_SPAD \
	((uint8_t) 19U)

#ifdef __cplusplus
}
#endif

#endif
