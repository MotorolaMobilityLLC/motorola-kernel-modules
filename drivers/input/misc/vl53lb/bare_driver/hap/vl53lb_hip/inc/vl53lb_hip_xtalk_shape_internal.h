/*******************************************************************************
* @file    vl53lb_hip_xtalk_shape_internal.h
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

#ifndef __VL53LB_HIP_XTALK_SHAPE_INTERNAL_H__
#define __VL53LB_HIP_XTALK_SHAPE_INTERNAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"

void vl53lb_hip_xtalk_shape_clear(
	const uint32_t                        median_bin,
	const uint32_t                        bin_width_mm,
	struct  vl53lb_hap_xtalk_shape_data  *pshape);

#ifdef __cplusplus
}
#endif

#endif
