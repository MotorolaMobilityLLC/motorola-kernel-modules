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

	uint32_t   cal_rate_margin_scaler;

	uint32_t   cal_rate_margin_mcps_per_spad;

	uint32_t   xmon_rate_gain_corr_factor;

	uint32_t   xmon_valid_mcps_per_spad_upper;

	uint32_t   xmon_change_max_samples;

	uint32_t   xmon_change_confidence_thresh_upper;

	uint32_t   xmon_change_confidence_thresh_lower;
};

struct vl53lb_hip_xmon_ip {

	uint32_t   xmon_rate_datum;

	uint32_t   xmon_status_init_en;
};

struct vl53lb_hip_xmon_accum {

	uint32_t   xmon_is_valid;

	uint32_t   xmon_accum_reset;

	uint32_t   xmon_rate_accum;

	uint32_t   xmon_sigma_accum;

	uint32_t   xmon_samples;

	uint32_t   xmon_change_delta;

	uint32_t   xmon_change_sign;

	uint32_t   xmon_change_thresh;
};

#ifdef __cplusplus
}
#endif

#endif
