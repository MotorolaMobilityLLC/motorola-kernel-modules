/*******************************************************************************
* @file    vl53lb_host_algo_processing_errors.h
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

#ifndef __VL53LB_HOST_ALGO_PROCESSING_ERRORS_H__
#define __VL53LB_HOST_ALGO_PROCESSING_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

 #define VL53LB_HOST_ALGO_PROCESSING_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HAP_INVALID_CONFIG \
	((int32_t) 128)

#define VL53LB_HAP_FUNC_ID__MAIN \
	((uint8_t) 0U)

#define VL53LB_HAP_FUNC_ID__VERSION \
	((uint8_t) 1U)

#define VL53LB_HAP_FUNC_ID__INIT \
	((uint8_t) 2U)

#define VL53LB_HAP_FUNC_ID__CONFIG \
	((uint8_t) 4U)

#define VL53LB_HAP_FUNC_ID__CONFIG_VERSION \
	((uint8_t) 5U)

#define VL53LB_HAP_FUNC_ID__NVM_CALIBRATION \
	((uint8_t) 6U)

#define VL53LB_HAP_FUNC_ID__NVM_CALIBRATION_VERSION \
	((uint8_t) 7U)

#define VL53LB_HAP_FUNC_ID__CONFIG_XTALK \
	((uint8_t) 8U)

#define VL53LB_HAP_FUNC_ID__TIMING \
	((uint8_t) 9U)

#define VL53LB_HAP_FUNC_ID__TIMING_VERSION \
	((uint8_t) 10U)

#define VL53LB_HAP_FUNC_ID__CONFIG_ENCODE \
	((uint8_t) 11U)

#define VL53LB_HAP_FUNC_ID__CONFIG_ENABLES \
	((uint8_t) 12U)

#define VL53LB_HAP_FUNC_ID__CALIBRATION \
	((uint8_t) 13U)

#define VL53LB_HAP_FUNC_ID__CALIBRATION_ENCODE \
	((uint8_t) 14U)

#define VL53LB_HAP_FUNC_ID__CALIBRATION_INIT \
	((uint8_t) 15U)

#define VL53LB_HAP_FUNC_ID__CHARACTERIZATION_ENCODE \
	((uint8_t) 16U)

#define VL53LB_HAP_FUNC_ID__CALIBRATION_CONFIG \
	((uint8_t) 17U)

#ifdef __cplusplus
}
#endif

#endif
