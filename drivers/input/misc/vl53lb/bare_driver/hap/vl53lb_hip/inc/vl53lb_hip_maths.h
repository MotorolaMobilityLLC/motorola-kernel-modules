/*******************************************************************************
* @file    vl53lb_hip_maths.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_MATHS_H__
#define __VL53LB_HIP_MATHS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"

int32_t vl53lb_hip_maths_get_version(
	struct vl53lb_version   *pversion);

uint32_t vl53lb_hip_maths_div_32d32_32(
	uint32_t  dividend,
	uint32_t  divisor,
	uint32_t  req_up_shift,
	uint32_t  max_value);

uint32_t vl53lb_hip_maths_effective_bins_per_pclk(
	uint32_t histo_bin_width);

uint32_t vl53lb_hip_maths_vcsel_shot_avg_applied(
	uint32_t tactive,
	uint32_t histo_bin_width,
	uint32_t tblank,
	uint32_t tdither_max);

uint32_t vl53lb_hip_maths_amb_events_per_bin_scaler(
	uint32_t    vcsel_shot_avg_applied,
	uint32_t    ranging_window_mult,
	uint32_t    effective_bins_per_pclk);

uint32_t vl53lb_hip_maths_amb_events_per_bin_frac(
	uint32_t     ambient_window_events,
	uint32_t     amb_events_per_bin_scaler);

uint32_t vl53lb_hip_maths_amb_events_per_bin_int(
	uint32_t     amb_events_per_bin_frac);

uint32_t vl53lb_hip_maths_amb_variance_per_bin(
	uint32_t  hist_ambient_counter,
	uint32_t  amb_events_per_bin_scaler,
	uint32_t  frac_bits);

uint32_t vl53lb_hip_maths_rate_mcps_24bit(
	uint32_t  events,
	uint32_t  duration_us,
	uint32_t  frac_bits);

uint32_t vl53lb_hip_maths_rate_mcps_30bit(
	uint32_t  events,
	uint32_t  duration_us,
	uint32_t  frac_bits);

uint32_t vl53lb_hip_maths_rate_mcps_per_spad(
	uint32_t  rate_mcps,
	uint32_t  effective_spad_count);

uint32_t vl53lb_hip_maths_median_phase(
	int32_t                         filta0,
	int32_t                         filta1,
	uint32_t                        median_bin);

int32_t vl53lb_hip_maths_range_mm(
	uint32_t    ref_phase,
	uint32_t    rtn_phase,
	int16_t     offset_mm,
	uint16_t    bin_width_mm,
	uint16_t    gain_corr_factor,
	uint8_t     range_ctrl_offset_corr_en,
	uint8_t     range_ctrl_clip_en);

uint32_t vl53lb_hip_maths_shape_linear_interp(
	int32_t   xd,
	int32_t   y0,
	int32_t   y1);

int32_t vl53lb_hip_maths_hist_amb_bin_events(
	struct  vl53lb_hap_hist_meta_data  *pmeta,
	struct  vl53lb_hap_hist_data       *pdata);

#ifdef __cplusplus
}
#endif

#endif
