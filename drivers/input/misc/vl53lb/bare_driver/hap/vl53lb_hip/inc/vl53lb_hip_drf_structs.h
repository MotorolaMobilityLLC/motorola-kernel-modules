/*******************************************************************************
* @file    vl53lb_hip_drf_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_DRF_STRUCTS_H__
#define __VL53LB_HIP_DRF_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_maths_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_drf_cfg {

	uint32_t   drf_range_mm_thresh_lower;

	uint32_t   drf_range_mm_thresh_upper;

	uint32_t   drf_range_ratio_thresh_lower;

	uint32_t   drf_range_ratio_thresh_upper;

	uint32_t   drf_events_ratio_thresh_upper;
};

struct vl53lb_hip_drf_data {

	uint32_t   range_ratio;

	uint32_t   events_thresh;

	uint32_t   status;
};

#ifdef __cplusplus
}
#endif

#endif
