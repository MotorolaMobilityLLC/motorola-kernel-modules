/*******************************************************************************
* @file    vl53lb_hip_corr1_maths.h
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

#ifndef _VL53LB_HIP_CORR1_MATHS_H_
#define _VL53LB_HIP_CORR1_MATHS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hip_corr1_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t vl53lb_hip_corr1_calc_bin_sigma(
	uint32_t  corr_hist,
	uint32_t  corr_xtalk,
	uint32_t  corr_snr_wrap_safety_events);

uint32_t vl53lb_hip_corr1_calc_bin_snr(
	uint32_t  corr_hist,
	uint32_t  corr_amb,
	uint32_t  corr_sigma);

uint32_t vl53lb_hip_corr1_calc_edge_snr(
	uint32_t                            min_amb_events_per_bin,
	uint32_t                            amb_events_per_bin_frac,
	uint32_t                            hist_bin_events0,
	uint32_t                            hist_bin_events1,
	uint32_t                            xtalk_bin_events0,
	uint32_t                            xtalk_bin_events1,
	struct  vl53lb_hip_edge1_snr_data  *pdata,
	struct  vl53lb_hip_edge1_snr_op    *pop);

uint32_t vl53lb_hip_corr1_calc_edge_phase(
	uint32_t  bin,
	uint32_t  amb_events_per_bin_frac,
	uint32_t  hist_bin_events0,
	uint32_t  hist_bin_events1);

uint32_t vl53lb_hip_corr1_calc_gradient_snr(
	uint32_t  corr_hist0,
	uint32_t  corr_hist1,
	uint32_t  corr_snr_wrap_safety_events);

uint32_t vl53lb_hip_corr1_shape_linear_interp(
	int32_t   xd,
	int32_t   y0,
	int32_t   y1,
	int32_t   ym);

#ifdef __cplusplus
}
#endif

#endif
