/*******************************************************************************
* @file    vl53lb_xc1_maps.h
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

#ifndef __VL53LB_XC1_MAPS_H__
#define __VL53LB_XC1_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_xc1_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_xc1_algo {

	struct vl53lb_xc1_error_t               err;

	struct vl53lb_xc1_ip_t                  ip;

	struct vl53lb_xc1_cfg_t                 cfg;

	struct vl53lb_xc1_timing_t              timing;

	struct vl53lb_xc1_status_t              xm_status;

	struct vl53lb_xc1_mon_samples_t         xm_samples;

	struct vl53lb_xc1_window_t              window;

	struct vl53lb_xc1_range_sums_t          rng_sums;

	struct vl53lb_xc1_hist_sums_t           hist_sums;

	struct vl53lb_xc1_status_t              status;

	struct vl53lb_xc1_range_avg_t           rng_avg;

	struct vl53lb_xc1_hist_avg_t            hist_avg;

	struct vl53lb_xc1_phase_shift_t         phase_shift;

	struct vl53lb_xc1_hist_avg_t            hist_shifted;

	struct vl53lb_xc1_rate_events_t         xr_events;

	struct vl53lb_xc1_rate_char_t           xr_char;

	struct vl53lb_xc1_shape_char_t          xs_char;

	struct vl53lb_xc1_mon_char_t            xm_char;

	struct vl53lb_hap_hist_pipe_cal_xtalk_rate xr_cal;

	struct vl53lb_xc1_shape_log_t           xs_log;

	struct vl53lb_xc1_linreg_data_t         lin_reg_tmp;

	struct vl53lb_xc1_linreg_op_t           lin_reg_op0;

	struct vl53lb_xc1_linreg_op_t           lin_reg_op1;

	struct vl53lb_hap_hist_pipe_cal_xtalk_shape xs_cal;

	struct vl53lb_xc1_shape_char_t          xs_decoded;
};

#ifdef __cplusplus
}
#endif

#endif
