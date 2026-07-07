/*******************************************************************************
* @file    vl53lb_hip_drf_maps.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_DRF_MAPS_H__
#define __VL53LB_HIP_DRF_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hip_drf_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_drf_algo {

	struct vl53lb_hip_drf_cfg               cfg;

	struct vl53lb_hip_drf_data              data;
};

#ifdef __cplusplus
}
#endif

#endif
