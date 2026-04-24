/*******************************************************************************
* @file    vl53lb_med_dmax_structs.h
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

#ifndef __VL53LB_MED_DMAX_STRUCTS_H__
#define __VL53LB_MED_DMAX_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_maths_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_med_dmax_cfg {

	uint32_t   dmax_amb_mode_sel;

	uint32_t   dmax_amb_source_sel;

	uint32_t   dmax_amb_op_reflectance_pc;

	uint32_t   dmax_amb_range_scaler;

	uint32_t   dmax_wrap__max_zero_phase;

	uint32_t   dmax_wrap__max_phase_margin;
};

struct vl53lb_med_dmax_ip {

	uint32_t   target_reflectance_pc;

	uint32_t   dcr_mcps_per_spad;

	uint32_t   dcr_rate_fractional_bits;
};

struct vl53lb_med_dmax_ffp {
	struct vl53lb_maths_ffp_u32_t tmp0;
	struct vl53lb_maths_ffp_u32_t tmp1;
	struct vl53lb_maths_ffp_u32_t tmp2;
	struct vl53lb_maths_ffp_u32_t tmp3;
};

struct vl53lb_med_dmax_dss_int {

	uint32_t   amb_reflectance_ratio;
	uint32_t   scaled_amb_mcps_per_spad;

	uint32_t   aligned_amb_mcps_per_spad;

	uint32_t   aligned_dcr_mcps_per_spad;

	uint32_t   total_mcps_per_spad;

	uint32_t   dss_tgt_rate_mcps_per_mpx;

	uint32_t   dss_req_effective_spad_per_mpx;
	uint32_t   dss_spad_count_per_mpx_1x;

	uint32_t   dss_spad_count_per_mpx_1x_frac;
	uint32_t   dss_spad_count_per_mpx_5x;
	uint32_t   dss_spad_count_per_mpx;

	uint32_t   dss_effective_spad_per_mpx;
};

struct vl53lb_med_dmax_dss_op {

	uint32_t   dss_spad_count;

	uint32_t   dss_effective_spad_count;
};

struct vl53lb_med_dmax_wrap_int {
	uint32_t   hist_no_of_bins;

	uint32_t   wrap_dmax_phase;
};

struct vl53lb_med_dmax_amb_rate {
	struct vl53lb_maths_ffp_u32_t amb_rate_mcps;
	struct vl53lb_maths_ffp_u32_t amb_rate_mcps_per_spad;
};

struct vl53lb_med_dmax_amb_int {

	uint32_t   cal_rate_dist_ratio;

	uint32_t   cal_rate_dist_ratio_sq;

	uint32_t   cal_rate_reflect_ratio;

	uint32_t   cal_rate_scaler;
	struct vl53lb_maths_ffp_u32_t cal_rate_mcps_per_spad;
	struct vl53lb_maths_ffp_u32_t sig_rate_scaler;
	struct vl53lb_maths_ffp_u32_t sig_events_scaler;
	struct vl53lb_maths_ffp_u32_t amb_rate_scaler;
	struct vl53lb_maths_ffp_u32_t amb_events_scaler;
	struct vl53lb_maths_ffp_u32_t dcr_events_scaler;
	struct vl53lb_maths_ffp_u32_t dmax_snr_sq;
	struct vl53lb_maths_ffp_u32_t dmax_snr_sq_sq;
	struct vl53lb_maths_ffp_u32_t dmax_numerator;
	struct vl53lb_maths_ffp_u32_t dmax_demominator_sq;
	struct vl53lb_maths_ffp_u32_t dmax_demominator;
	struct vl53lb_maths_ffp_u32_t dmax_amb_dmax_sq;
	struct vl53lb_maths_ffp_u32_t dmax_amb_dmax;
};

struct vl53lb_med_dmax_events {
	struct vl53lb_maths_ffp_u32_t sig_events_1m;
	struct vl53lb_maths_ffp_u32_t amb_events;
	struct vl53lb_maths_ffp_u32_t dcr_events;
};

struct vl53lb_med_dmax_op {

	struct vl53lb_maths_ffp_u32_t ffp_amb_dmax_mm;

	uint32_t   amb_dmax_mm;

	uint32_t   wrap_dmax_mm;

	uint32_t   system_dmax_mm;
};

#ifdef __cplusplus
}
#endif

#endif
