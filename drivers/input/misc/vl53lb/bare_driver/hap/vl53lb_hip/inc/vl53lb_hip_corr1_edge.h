/*******************************************************************************
* @file    vl53lb_hip_corr1_edge.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIP_CORR1_EDGE_H_
#define _VL53LB_HIP_CORR1_EDGE_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_corr1_structs.h"
#include "vl53lb_hip_corr1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_hip_corr1_find_xtalk_edge_fsm_init(
	struct  vl53lb_hip_corr1_xtalk_edge_fsm  *pfsm);

void vl53lb_hip_corr1_find_xtalk_edge_fsm_update(
	int32_t                                   bin,
	uint32_t                                  bin_snr,
	uint32_t                                  bin_thresh,
	uint32_t                                  edge_gradient,
	uint32_t                                  edge_snr,
	uint32_t                                  edge_thresh,
	int32_t                                   max_window,
	struct  vl53lb_hip_corr1_xtalk_edge_fsm  *pfsm);

void vl53lb_hip_corr1_find_xtalk_edge(
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork,
	struct  vl53lb_hap_target_corr_data  *ptgt_corr);

void vl53lb_hip_corr1_xtalk_edge_status(
	struct vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct vl53lb_hap_rng_target_data   *pref_target,
	struct vl53lb_hap_xmon_edge_data    *pedge,
	struct vl53lb_hap_rng_xtalk_data    *prng_xtalk);

#ifdef __cplusplus
}
#endif

#endif
