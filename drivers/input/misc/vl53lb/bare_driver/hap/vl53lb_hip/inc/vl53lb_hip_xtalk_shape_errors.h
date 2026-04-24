/*******************************************************************************
* @file    vl53lb_hip_xtalk_shape_errors.h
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

#ifndef __VL53LB_HIP_XTALK_SHAPE_ERRORS_H__
#define __VL53LB_HIP_XTALK_SHAPE_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP_XTALK_SHAPE_NO_ERROR \
	((uint32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__GET_VERSION \
	((uint8_t) 1U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__GENERIC_INIT \
	((uint8_t) 2U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__DECODE \
	((uint8_t) 3U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__WIDEN_AND_SHIFT \
	((uint8_t) 4U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__MAIN \
	((uint8_t) 5U)

#ifdef __cplusplus
}
#endif

#endif
