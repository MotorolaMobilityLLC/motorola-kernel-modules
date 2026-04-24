/*******************************************************************************
* @file    vl53lb_hip_corr1_structs.h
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

#ifndef __VL53LB_HIP_CORR1_STRUCTS_H__
#define __VL53LB_HIP_CORR1_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hip_corr1_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_edge1_snr_data {

	uint32_t   amb_events_per_bin_frac_clipped;

	uint32_t   xtalk_bin_events_sum_clipped;
};

struct vl53lb_hip_edge1_snr_op {

	uint32_t   edge_snr_value;

	uint8_t    edge_snr_amb_clip_warning;

	uint8_t    edge_snr_xtalk_clip_warning;
};

struct vl53lb_hip_corr1_cfg {

	uint32_t   corr_rectangular_pulse_en;

	int32_t    corr_shape_peak_location;

	uint32_t   corr_shape_widen_left;

	uint32_t   corr_shape_widen_right;

	uint32_t   corr_peak_sigma_coeff;

	uint32_t   corr_gradient_snr_thresh;

	int32_t    corr_gradient_max_window;
};

struct vl53lb_hip_corr1_filter {

	uint32_t   coeffs_data[VL53LB_DEF__CORR_FILTER_COEFFS_SIZE];

	int32_t    coeffs_size;
	int32_t    latency;
};

struct vl53lb_hip_corr1_ip {

	uint32_t   corr_ctrl_xtalk_en;

	uint32_t   corr_ctrl_closest_en;

	int32_t    corr_window_start;

	int32_t    corr_window_end;

	uint32_t   corr_amb;
};

struct vl53lb_hip_corr1_min {

	uint32_t   corr_init;

	uint32_t   corr_min;

	uint32_t   corr_amb;
};

struct vl53lb_hip_corr1_hist {

	int32_t    no_of_bins;

	uint32_t   amb_events_per_bin;

	uint32_t   data[VL53LB_DEF__HIP_CORR1_MAX_BINS];
};

struct vl53lb_hip_corr1_widen {

	int32_t    ip_peak_phase;

	int32_t    op_bin_phase;

	int32_t    op_peak_phase;

	int32_t    phase_offset;

	int32_t    interp_bin_phase;

	int32_t    interp_frac_phase;

	int32_t    interp_bin_idx;
};

struct vl53lb_hip_corr1_xtalk_edge_fsm {

	int32_t    state;

	int32_t    is_bin_valid;

	int32_t    is_edge_valid;

	int32_t    start_bin;

	int32_t    end_bin;

	int32_t    edge_location;

	uint32_t   edge_gradient;

	uint32_t   edge_snr;
};

#ifdef __cplusplus
}
#endif

#endif
