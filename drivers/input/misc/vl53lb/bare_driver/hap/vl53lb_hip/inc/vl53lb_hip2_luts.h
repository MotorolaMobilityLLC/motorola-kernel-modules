/*******************************************************************************
* @file    vl53lb_hip2_luts.h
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

#ifndef __VL53LB_HIP2_LUTS_H__
#define __VL53LB_HIP2_LUTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP2_CHECKER_MODE__INVALID \
	((int32_t) 0)
#define VL53LB_HIP2_CHECKER_MODE__LESS_THAN \
	((int32_t) 1)
#define VL53LB_HIP2_CHECKER_MODE__GREATER_THAN \
	((int32_t) 2)
#define VL53LB_HIP2_CHECKER_TYPE__INVALID \
	((int32_t) 0)
#define VL53LB_HIP2_CHECKER_TYPE__RATE \
	((int32_t) 1)
#define VL53LB_HIP2_CHECKER_TYPE__SNR \
	((int32_t) 2)

#ifdef __cplusplus
}
#endif

#endif
