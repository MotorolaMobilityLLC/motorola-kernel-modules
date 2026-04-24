/*******************************************************************************
* @file    vl53lb_maths_luts.h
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

#ifndef __VL53LB_MATHS_LUTS_H__
#define __VL53LB_MATHS_LUTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_MATHS_ERROR__OK \
	((int32_t) 0)

#define VL53LB_MATHS_ERROR__OVERFLOW \
	((int32_t) 1)

#define VL53LB_MATHS_ERROR__DIVIDE_BY_ZERO \
	((int32_t) 2)

#define VL53LB_MATHS_ERROR__DIVIDE_FRAC_BITS \
	((int32_t) 3)

#define VL53LB_MATHS_ERROR__NULL_PTR \
	((int32_t) 4)

#ifdef __cplusplus
}
#endif

#endif
