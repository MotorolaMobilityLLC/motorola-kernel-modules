/*******************************************************************************
* @file    vl53lb_hip_pw_hist_internal.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIP_PW_HIST_INTERNAL_H_
#define _VL53LB_HIP_PW_HIST_INTERNAL_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_pw_hist_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_hip_pw_hist_init_input(
	struct  vl53lb_hap_hist_pipe_cfg    *pcfg,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_hist_data        *pxtalk,
	struct  vl53lb_hip_pw_hist_algo     *palgo);

int32_t vl53lb_hip_pw_hist_window_bin_idx(
	int32_t peak_location,
	int8_t  offset);

int32_t vl53lb_hip_pw_hist_search_bin_idx(
	int32_t peak_location,
	int8_t  offset);

void vl53lb_hip_pw_hist_init_window(
	struct  vl53lb_hap_hist_pipe_cfg      *pcfg,
	struct  vl53lb_hap_rng_target_data    *ptgt,
	struct  vl53lb_hip_pw_hist_algo       *palgo);

void vl53lb_hip_pw_hist_clear(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_work     *pwork);

void vl53lb_hip_pw_hist_filter(
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork);

void vl53lb_hip_pw_hist_search(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork);

void vl53lb_hip_pw_hist_events(
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_hist_data        *pxtalk,
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork);

#ifdef __cplusplus
}
#endif

#endif
