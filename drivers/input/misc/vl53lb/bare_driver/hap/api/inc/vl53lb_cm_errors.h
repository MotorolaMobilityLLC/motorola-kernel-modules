/*******************************************************************************
* @file    vl53lb_cm_errors.h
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

#ifndef __VL53LB_CM_ERRORS_H__
#define __VL53LB_CM_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_CM_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_CM_INVALID_DATA_SIZE \
	((int32_t) 1)

#define VL53LB_CM_INVALID_ENABLES \
	((int32_t) 2)

#define VL53LB_CM_FUNC_ID__MAIN \
	((uint8_t) 0)

#define VL53LB_CM_FUNC_ID__VERSION \
	((uint8_t) 1)

#define VL53LB_CM_FUNC_ID__ENCODE \
	((uint8_t) 2)

#define VL53LB_CM_FUNC_ID__XTALK_DECODE \
	((uint8_t) 3)

#define VL53LB_CM_FUNC_ID__XTALK_ENCODE \
	((uint8_t) 4)

#ifdef __cplusplus
}
#endif

#endif
