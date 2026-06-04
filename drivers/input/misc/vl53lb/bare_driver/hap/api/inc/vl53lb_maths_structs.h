/*******************************************************************************
* @file    vl53lb_maths_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_MATHS_STRUCTS_H__
#define __VL53LB_MATHS_STRUCTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_maths_ffp_u32_t {

	uint32_t   u32_value;

	uint32_t   frac_bits;

	int32_t    status;
};

#ifdef __cplusplus
}
#endif

#endif
