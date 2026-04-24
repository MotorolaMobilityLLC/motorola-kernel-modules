/*******************************************************************************
* @file    vl53lb_maths_limits.h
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
#ifndef __VL53LB_MATHS_LIMITS_H__
#define __VL53LB_MATHS_LIMITS_H__


#ifdef __cplusplus
extern "C"
{
#endif

#include "vl53lb_hap_types.h"
/**
 * @defgroup PLATFORM_ALGO_LIMITS Platform Algo Limits
 * @brief Platform algo limit definitions
 * @{
 */


/** uint32_t maximum value */
#define VL53LB_UINT32_MAX   ((uint32_t) 4294967295U)
/** uint32_t minimum value */
#define VL53LB_UINT32_MIN   ((uint32_t) 0U)
/** int32_t maximum value */
#define VL53LB_INT32_MAX    ((int32_t) 2147483647)
/** int32_t minimum value */
#define VL53LB_INT32_MIN    ((int32_t) (-2147483647 - 1))
/** uint16_t maximum value */
#define VL53LB_UINT16_MAX   ((uint16_t) 65535U)
/** uint16_t minimum value */
#define VL53LB_UINT16_MIN   ((uint16_t) 0U)
/** int16_t maximum value */
#define VL53LB_INT16_MAX    ((int16_t) 32767)
/** int16_t minimum value */
#define VL53LB_INT16_MIN   ((int16_t) -32768)
/** uint8_t maximum value */
#define VL53LB_UINT8_MAX   ((uint8_t) 255U)
/** uint8_t minimum value */
#define VL53LB_UINT8_MIN   ((uint8_t) 0U)
/** int8_t maximum value */
#define VL53LB_INT8_MAX    ((int8_t) 127)
/** int8_t minimum value */
#define VL53LB_INT8_MIN    ((int8_t) -128)

/**
 * }@
 */

#ifdef __cplusplus
}
#endif

#endif /* __VL53LB_MATHS_LIMITS_H__ */
