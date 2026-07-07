/*******************************************************************************
* @file    vl53lb_hip_xmon_internal.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_XMON_INTERNAL_H__
#define __VL53LB_HIP_XMON_INTERNAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xmon_maps.h"

int32_t vl53lb_hip_xmon_set_config(
	uint32_t                       distance_mode,
	struct  vl53lb_hip_xmon_algo  *palgo);

void vl53lb_hip_xmon_accum_clear(
	struct vl53lb_hip_xmon_accum  *pdata);

void vl53lb_hip_xmon_rate_clear(
	struct vl53lb_hip_xmon_cfg                  *pcfg,
	struct vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct vl53lb_hap_device_results            *presults);

void vl53lb_hip_xmon_calc_xmon_rate_datum(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_hist_pipe_cfg             *pcfg,
	struct  vl53lb_hip_xmon_ip                   *pip);

uint32_t vl53lb_hip_xmon_calc_rate_per_spad(
	uint32_t events,
	uint32_t duration_us,
	uint32_t effective_spad_count,
	uint32_t rate_gain_corr_factor,
	uint32_t frac_bits);

void vl53lb_hip_xmon_rate_status(
	struct vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct vl53lb_hip_xmon_cfg                  *pcfg,
	struct vl53lb_hap_xmon_edge_data            *pedge,
	struct vl53lb_hap_xmon_window_data          *pwindow,
	struct vl53lb_hap_rng_target_data           *ptarget,
	struct vl53lb_hap_rng_xtalk_data            *prates);

void vl53lb_hip_xmon_adaptive_xtalk_rate(
	struct vl53lb_hap_hist_pipe_cfg    *phist_cfg,
	struct vl53lb_hip_xmon_cfg         *palgo_cfg,
	struct vl53lb_hap_rng_xtalk_data   *prates);

#ifdef __cplusplus
}
#endif

#endif
