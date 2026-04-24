/*******************************************************************************
* @file    vl53lb_hip2_defs.h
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

#ifndef __VL53LB_HIP2_DEFS_H__
#define __VL53LB_HIP2_DEFS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__HIP2_MAX_TARGET_CHECKERS \
	((int32_t) 2)
#define VL53LB_DEF__HIP2_CONFIG_BUFFER_SIZE \
	((uint32_t) 193U)
#define VL53LB_DEF__HIP2_XTALK_BUFFER_SIZE \
	((uint32_t) 30U)
#define VL53LB_DEF__HIP2_NVM_BUFFER_SIZE \
	((uint32_t) 61U)
#define VL53LB_DEF__HIP2_RANGE_PACKET_BUFFER_SIZE \
	((uint32_t) 585U)

#ifdef __cplusplus
}
#endif

#endif
