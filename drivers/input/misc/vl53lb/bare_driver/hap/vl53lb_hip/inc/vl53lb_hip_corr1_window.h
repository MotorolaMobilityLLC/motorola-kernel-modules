/*******************************************************************************
* @file    vl53lb_hip_corr1_window.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIP_CORR1_PULSE_H_
#define _VL53LB_HIP_CORR1_PULSE_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_corr1_structs.h"
#include "vl53lb_hip_corr1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_hip_corr1_find_xtalk_window_fsm_init(
	struct  vl53lb_hap_xmon_window_data  *pfsm);

void vl53lb_hip_corr1_find_xtalk_window_fsm_update(
	int32_t                               bin,
	uint32_t                              bin_events,
	uint32_t                              bin_snr,
	uint32_t                              thresh_events,
	uint32_t                              thresh_snr,
	int32_t                               xmon_location,
	int32_t                               max_window,
	struct  vl53lb_hap_xmon_window_data  *pfsm);

void vl53lb_hip_corr1_find_xtalk_window(
	uint32_t                              thresh_events,
	int32_t                               xmon_location,
	struct  vl53lb_hap_hist_data         *phist,
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork,
	struct  vl53lb_hap_rng_target_data   *ptgt_xmon,
	struct  vl53lb_hap_xmon_window_data  *pfsm);

#ifdef __cplusplus
}
#endif

#endif
