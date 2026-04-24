/*******************************************************************************
* @file    vl53lb_hip2_internal.h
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

#ifndef _VL53LB_HIP2_INTERNAL_H_
#define _VL53LB_HIP2_INTERNAL_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip2_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_hip2_check_input(
	uint8_t                             func_id,
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_hip2_algo           *palgo,
	struct  vl53lb_hip2_work           *pwork);

void vl53lb_hip2_clear_rng_xtalk_data(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *pdata);

void vl53lb_hip2_clear_xtalk_hist_data(
	struct  vl53lb_hap_hist_data    *pip_hist,
	struct  vl53lb_hap_hist_data    *pxtalk_hist);

void vl53lb_hip2_clear_rng_channel_data(
	struct  vl53lb_hap_rng_channel_data *pchan);

void vl53lb_hip2_clear_rng_target_data(
	struct  vl53lb_hap_rng_target_data *ptgt);

void vl53lb_hip2_ambient_rate(
	struct  vl53lb_hap_hist_data         *phist,
	struct  vl53lb_hap_hist_meta_data    *pmeta,
	struct  vl53lb_hap_rng_common_data   *pcommon,
	struct  vl53lb_hap_rng_channel_data  *pchannel);

void vl53lb_hip2_peak_rate_calc_rate_scaler(
	struct  vl53lb_hap_hist_pipe_cfg       *pcfg,
	struct  vl53lb_hap_hist_channel_data   *pchannel,
	struct  vl53lb_hip2_rate_data          *pdata);

void vl53lb_hip2_peak_rate(
	struct  vl53lb_hap_hist_data          *phist,
	struct  vl53lb_hap_hist_meta_data     *pmeta,
	struct  vl53lb_hap_hist_pipe_cfg      *pcfg,
	struct  vl53lb_hap_rng_common_data    *pcommon,
	struct  vl53lb_hip2_rate_data         *pdata,
	struct  vl53lb_hap_rng_target_data    *ptgt);

void vl53lb_hip2_median_range(
	uint32_t                              hist__type,
	int16_t                               cal_offset_mm,
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hap_hist_meta_data    *pmeta,
	struct  vl53lb_hap_rng_target_data   *pref_target,
	struct  vl53lb_hap_rng_target_data   *prtn_target);

uint32_t vl53lb_hip2_target_checker(
	struct  vl53lb_hip2_checker_cfg       *pcfg,
	struct  vl53lb_hap_target_range_data  *prng);

void vl53lb_hip2_target_status(
	struct  vl53lb_hip2_checkers_cfg    *pcfg,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_rng_target_data  *ptarget);

#ifdef __cplusplus
}
#endif

#endif
