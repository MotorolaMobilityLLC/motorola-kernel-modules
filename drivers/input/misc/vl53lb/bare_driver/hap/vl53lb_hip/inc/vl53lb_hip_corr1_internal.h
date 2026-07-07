/*******************************************************************************
* @file    vl53lb_hip_corr1_internal.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIP_CORR1_INTERNAL_H_
#define _VL53LB_HIP_CORR1_INTERNAL_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_corr1_structs.h"
#include "vl53lb_hip_corr1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_hip_corr1_init_default(
	uint8_t                            hist_type,
	struct  vl53lb_hap_hist_pipe_cfg  *pcfg,
	struct  vl53lb_hip_corr1_algo     *palgo);

void vl53lb_hip_corr1_init_xtalk_edge(
	struct  vl53lb_hap_hist_pipe_cfg  *pcfg,
	struct  vl53lb_hip_corr1_algo     *palgo);

void vl53lb_hip_corr1_init_coeffs(
	struct  vl53lb_hap_hist_pipe_cfg  *pcfg,
	struct  vl53lb_hip_corr1_algo     *palgo);

int32_t vl53lb_hip_corr1_shape_init(
	uint32_t                         distance_mode,
	uint32_t                         force_rectangular_pulse,
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pshape);

void vl53lb_hip_corr1_clear_xmon_edge(
	struct  vl53lb_hap_xmon_edge_data *pedge);

void vl53lb_hip_corr1_clear_rng_xtalk_data(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *pdata);

void vl53lb_hip_corr1_clear_target(
	struct  vl53lb_hap_rng_target_data *ptgt);

void vl53lb_hip_corr1_copy_target(
	struct  vl53lb_hap_rng_target_data *psrc,
	struct  vl53lb_hap_rng_target_data *pdest);

void vl53lb_hip_corr1_clear_work_peak(
	struct  vl53lb_hip_corr1_work    *pwork);

void vl53lb_hip_corr1_clear_results(
	struct  vl53lb_hap_device_results  *presults);

void vl53lb_hip_corr1_clear(
	struct  vl53lb_hap_device_results  *presults,
	struct  vl53lb_hip_corr1_work      *pwork);

void vl53lb_hip_corr1_padded_hist(
	struct  vl53lb_hap_hist_data     *pip,
	struct  vl53lb_hip_corr1_filter  *pfilter,
	struct  vl53lb_hip_corr1_hist    *pop);

void vl53lb_hip_corr1_filter_init(
	struct  vl53lb_hip_corr1_algo  *palgo,
	struct  vl53lb_hip_corr1_work  *pwork);

void vl53lb_hip_corr1_filter(
	int32_t                           bs,
	int32_t                           be,
	uint32_t                          corr_amb,
	struct  vl53lb_hip_corr1_hist    *phist,
	struct  vl53lb_hip_corr1_filter  *pfilter,
	struct  vl53lb_hap_corr_data     *pcorr);

void vl53lb_hip_corr1_filter_min(
	struct  vl53lb_hip_corr1_algo  *palgo,
	struct  vl53lb_hip_corr1_work  *pwork);

void vl53lb_hip_corr1_calc_xtalk(
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork,
	struct  vl53lb_hap_target_corr_data  *ptgt_corr);

uint32_t vl53lb_hip_corr1_bin_valid(
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hap_target_corr_data  *ptgt_corr);

uint32_t vl53lb_hip_corr1_find_peak(
	struct  vl53lb_hap_hist_pipe_cfg   *pcfg,
	struct  vl53lb_hip_corr1_algo      *palgo,
	struct  vl53lb_hip_corr1_work      *pwork,
	struct  vl53lb_hap_rng_target_data *ptgt);

uint32_t vl53lb_hip_corr1_shape_scale_factor(
	struct  vl53lb_hip_corr1_cfg         *pcfg,
	struct  vl53lb_hap_corr_data         *pshape,
	struct  vl53lb_hap_target_corr_data  *ppeak);

void vl53lb_hip_corr1_save_target_strongest_first_order(
	struct   vl53lb_hap_rng_target_data   *pnew_tgt,
	struct   vl53lb_hap_rng_targets_data  *ptgts);

void vl53lb_hip_corr1_save_target_closest_first_order(
	struct   vl53lb_hap_rng_target_data   *pnew_tgt,
	struct   vl53lb_hap_rng_targets_data  *ptgts);

int32_t vl53lb_hip_corr1_interp_location(
	int32_t                          ip_peak_location,
	int32_t                          op_bin_idx,
	struct  vl53lb_hip_corr1_cfg    *pcfg,
	struct  vl53lb_hip_corr1_widen  *pdata);

void vl53lb_hip_corr1_widen_and_shift(
	struct  vl53lb_hap_corr_data        *pip_shape,
	struct  vl53lb_hip_corr1_cfg        *pcfg,
	struct  vl53lb_hip_corr1_widen      *pdata,
	struct  vl53lb_hap_corr_data        *pop_shape);

#ifdef __cplusplus
}
#endif

#endif
