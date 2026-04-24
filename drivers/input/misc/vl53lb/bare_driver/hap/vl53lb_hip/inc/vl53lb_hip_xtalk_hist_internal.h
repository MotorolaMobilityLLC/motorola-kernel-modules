/*******************************************************************************
* @file    vl53lb_hip_xtalk_hist_internal.h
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

#ifndef __VL53LB_HIP_XTALK_HIST_INTERNAL_H__
#define __VL53LB_HIP_XTALK_HIST_INTERNAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xtalk_hist_structs.h"

void vl53lb_hip_xtalk_hist_adaptive_rate(
	struct  vl53lb_hap_hist_pipe_cfg             *pcfg,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *prate);

void vl53lb_hip_xtalk_hist_applied_rate(
	struct  vl53lb_hap_hist_meta_data            *pmeta,
	struct  vl53lb_hap_hist_channel_data         *pchannel,
	struct  vl53lb_hap_hist_pipe_cfg             *pcfg,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *prate,
	struct  vl53lb_hip_xtalk_hist_rate_data      *pdata);

uint32_t vl53lb_hip_xtalk_hist_events_per_bin(
	uint16_t  effective_spad_count,
	uint32_t  bin_duration_us,
	uint32_t  rate_mcps_per_spad,
	uint32_t  rate_fractional_bits);

int32_t vl53lb_hip_xtalk_hist_median_phase(
	uint32_t                                   ref_median_phase,
	uint32_t                                   bin_width_mm,
	int32_t                                    cal_offset_median_range_mm,
	struct  vl53lb_hip_xtalk_hist_phase_data  *pdata);

uint32_t vl53lb_hip_xtalk_hist_interp_location(
	int32_t                                    xtalk_bin_idx,
	uint32_t                                   xtalk_median_phase,
	uint32_t                                   shape_median_phase,
	struct  vl53lb_hap_hist_pipe_cfg          *pcfg,
	struct  vl53lb_hip_xtalk_hist_widen_data  *pdata);

uint32_t vl53lb_hip_xtalk_hist_widen_and_shift(
	int32_t                                    xtalk_bin_idx,
	uint32_t                                   xtalk_median_phase,
	struct  vl53lb_hap_xtalk_shape_data       *pshape,
	struct  vl53lb_hap_hist_pipe_cfg          *pcfg,
	struct  vl53lb_hip_xtalk_hist_widen_data  *pdata);

#ifdef __cplusplus
}
#endif

#endif
