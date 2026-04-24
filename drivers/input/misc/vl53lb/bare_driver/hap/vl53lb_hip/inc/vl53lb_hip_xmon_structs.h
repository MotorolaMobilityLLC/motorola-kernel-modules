/*******************************************************************************
* @file    vl53lb_hip_xmon_structs.h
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

#ifndef __VL53LB_HIP_XMON_STRUCTS_H__
#define __VL53LB_HIP_XMON_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_maths_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_xmon_cfg {

	uint32_t   rate_gain_corr_factor;
};

#ifdef __cplusplus
}
#endif

#endif
