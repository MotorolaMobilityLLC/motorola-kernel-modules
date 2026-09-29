/*******************************************************************************
* @file    vl53lb_hip_xtalk_shape.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_XTALK_SHAPE_H__
#define __VL53LB_HIP_XTALK_SHAPE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xshape_maps.h"

int32_t vl53lb_hip_xtalk_shape_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_xtalk_shape_set_defaults(
	struct  vl53lb_hip_xshape_algo   *palgo);

int32_t vl53lb_hip_xtalk_shape_decode(
	struct  vl53lb_hap_algo_input          *pdevice,
	struct  vl53lb_hip_xshape_algo         *palgo,
	struct  vl53lb_hap_xtalk_shape_data    *pshape);

#ifdef __cplusplus
}
#endif

#endif
