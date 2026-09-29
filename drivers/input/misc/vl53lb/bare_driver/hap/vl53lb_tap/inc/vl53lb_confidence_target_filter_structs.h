/*******************************************************************************
* @file    vl53lb_confidence_target_filter_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_CONFIDENCE_TARGET_FILTER_STRUCTS_H__
#define __VL53LB_CONFIDENCE_TARGET_FILTER_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_maths_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_anchor_rule {

	int32_t lhs;

	int32_t rhs;

	uint32_t search;

	int32_t left_start;

	int32_t left_end;

	int32_t right_start;

	int32_t right_end;
};

struct vl53lb_confidence_target_filter_config {

	uint32_t increment_min;

	uint32_t increment_max;

	uint32_t increment_offset;

	int32_t base_snr_threshold;

};

struct vl53lb_confidence_target_filter_dev {

	int32_t threshold_adaptive[VL53LB_DEF__HIP_HIST_MAX_BINS];

	struct vl53lb_confidence_target_filter_config config;

	struct vl53lb_anchor_rule anchor_rules;

	struct vl53lb_maths_ffp_u32_t temp_ffp1;

	struct vl53lb_maths_ffp_u32_t temp_ffp2;

	int32_t tmp0;
};

#ifdef __cplusplus
}
#endif

#endif
