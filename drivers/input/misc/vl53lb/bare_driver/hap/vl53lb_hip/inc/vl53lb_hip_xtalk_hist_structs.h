/*******************************************************************************
* @file    vl53lb_hip_xtalk_hist_structs.h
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

#ifndef __VL53LB_HIP_XTALK_HIST_STRUCTS_H__
#define __VL53LB_HIP_XTALK_HIST_STRUCTS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_xtalk_hist_rate_data {

	int32_t    xtalk_rate_temperature_delta;

	int32_t    xtalk_rate_temperature_mult;

	int32_t    xtalk_rate_temperature_scaler;

	uint32_t   xtalk_applied_mcps_per_spad;

	uint32_t   xtalk_events_per_bin;
};

struct vl53lb_hip_xtalk_hist_phase_data {

	uint32_t   xtalk_offset_phase;

	uint32_t   xtalk_offset_mag;

	uint32_t   xtalk_offset_neg;

	uint32_t   xtalk_median_phase;
};

struct vl53lb_hip_xtalk_hist_widen_data {

	uint32_t   xtalk_median_phase_adjusted;

	uint32_t   xtalk_bin_phase;

	uint32_t   shape_median_phase;

	uint32_t   phase_offset;

	uint32_t   shape_bin_phase;

	uint32_t   shape_frac_phase;

	uint32_t   shape_bin_idx;
};

#ifdef __cplusplus
}
#endif

#endif
