/*******************************************************************************
* @file    vl53lb_hip_corr_gen1.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_MT_CORR_GEN1_H__
#define __VL53LB_HIP_MT_CORR_GEN1_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_corr1_maps.h"

int32_t vl53lb_hip_corr_gen1_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_corr_gen1_set_defaults(
	struct  vl53lb_hip_corr1_algo   *palgo);

int32_t vl53lb_hip_corr_gen1_start_rng_init(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork);

int32_t vl53lb_hip_corr_gen1_min_value(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork);

int32_t vl53lb_hip_corr_gen1_xtalk_edge(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork);

int32_t vl53lb_hip_corr_gen1_xtalk_window(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork);

int32_t vl53lb_hip_corr_gen1_peak_init(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist,
	struct  vl53lb_hap_hist_data      *pxtalk,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork);

int32_t vl53lb_hip_corr_gen1_peak_finder(
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_hip_corr1_algo      *palgo,
	struct  vl53lb_hip_corr1_work      *pwork,
	struct  vl53lb_hap_rng_target_data *ptgt);

int32_t vl53lb_hip_corr_gen1_peak_subtract(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_corr1_algo       *palgo,
	struct  vl53lb_hip_corr1_work       *pwork);

int32_t vl53lb_hip_corr_gen1_save_target(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hap_algo_input       *pdevice);

#ifdef __cplusplus
}
#endif

#endif
