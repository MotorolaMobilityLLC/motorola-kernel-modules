/*******************************************************************************
* @file    vl53lb_maths_int_sqrt.h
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

#ifndef __VL53LB_MATHS_INT_SQRT_H__
#define __VL53LB_MATHS_INT_SQRT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"

uint32_t vl53lb_integer_sqrt(const uint32_t num);

uint64_t vl53lb_integer_sqrt_64(const uint64_t num);

#ifdef __cplusplus
}
#endif

#endif
