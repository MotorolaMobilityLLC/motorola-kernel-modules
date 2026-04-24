/*******************************************************************************
* @file    vl53lb_xc1_internal.h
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

#ifndef __VL53LB_XC1_INTERNAL_H__
#define __VL53LB_XC1_INTERNAL_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_xc1_set_ip_defaults(
	struct  vl53lb_xc1_ip_t  *pip);

void vl53lb_xc1_set_cfg_defaults(
	struct  vl53lb_xc1_cfg_t  *pcfg);

void vl53lb_xc1_clear(
	struct  vl53lb_xc1_algo           *palgo);

int32_t vl53lb_xc1_check_input(
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_xc1_algo           *palgo);

void vl53lb_xc1_update_monitor_samples(
	uint32_t                            cal_select,
	struct  vl53lb_hap_rng_xtalk_data  *pxmon,
	struct  vl53lb_xc1_mon_samples_t   *psamples);

int32_t vl53lb_xc1_calc_monitor_stats(
	struct  vl53lb_xc1_mon_samples_t *pdata,
	struct  vl53lb_xc1_mon_char_t    *pstats);

void vl53lb_xc1_calc_timing(
	struct  vl53lb_hap_device_results  *pdevice_res,
	struct  vl53lb_hap_device_cfg      *pdevice_cfg,
	struct  vl53lb_xc1_timing_t        *ptiming);

int32_t vl53lb_xc1_is_stream_count_valid(
	struct  vl53lb_hap_rng_meta_data  *prng_meta,
	struct  vl53lb_xc1_cfg_t          *palgo_cfg,
	struct  vl53lb_xc1_status_t       *pstatus);

int32_t vl53lb_xc1_is_range_valid(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_ip_t           *palgo_ip,
	struct  vl53lb_xc1_cfg_t          *palgo_cfg,
	struct  vl53lb_xc1_status_t       *pstatus);

void vl53lb_xc1_update_range_sums(
	struct  vl53lb_hap_device_results   *pdevice,
	struct  vl53lb_xc1_range_sums_t     *psums);

void vl53lb_xc1_update_hist_sums(
	struct  vl53lb_hap_device_results   *pdevice,
	struct  vl53lb_xc1_algo            *palgo);

int32_t vl53lb_xc1_calc_range_means(
	uint32_t              valid_sample_count,
	struct  vl53lb_xc1_range_sums_t   *psums,
	struct  vl53lb_xc1_range_avg_t    *pavg);

uint32_t vl53lb_xc1_calc_amb_events_per_bin(
	uint32_t  hist_ambient_counter,
	uint32_t  amb_events_per_bin_scaler);

int32_t vl53lb_xc1_calc_hist_means(
	uint32_t              valid_sample_count,
	struct  vl53lb_xc1_timing_t     *ptiming,
	struct  vl53lb_xc1_hist_sums_t  *psums,
	struct  vl53lb_xc1_hist_avg_t   *pavg);

void vl53lb_xc1_calc_xtalk_rate_window(
	struct  vl53lb_xc1_algo            *palgo);

void vl53lb_xc1_calc_events(
	struct  vl53lb_xc1_window_t       *pwindow,
	struct  vl53lb_xc1_hist_avg_t     *phist,
	struct  vl53lb_xc1_rate_events_t  *pevents);

int32_t vl53lb_xc1_calc_rate_char(
	struct  vl53lb_xc1_cfg_t         *pcfg,
	struct  vl53lb_xc1_timing_t      *ptiming,
	struct  vl53lb_xc1_rate_events_t *pevents,
	struct  vl53lb_xc1_range_avg_t   *prng_avg,
	struct  vl53lb_xc1_rate_char_t   *pchar);

void vl53lb_xc1_calc_rate_cal(
	struct  vl53lb_xc1_algo   *palgo);

void vl53lb_xc1_calc_phase_shift(
	uint32_t                           ip_phase,
	uint32_t                           op_phase,
	struct  vl53lb_xc1_phase_shift_t  *pshift);

int32_t vl53lb_xc1_hist_linear_interp(
	int32_t   xd,
	int32_t   y0,
	int32_t   y1);

void vl53lb_xc1_hist_shift(
	uint32_t                           op_median_bin,
	struct  vl53lb_xc1_hist_avg_t     *pavg,
	struct  vl53lb_xc1_phase_shift_t  *pphase,
	struct  vl53lb_xc1_hist_avg_t     *pshifted);

void vl53lb_xc1_calc_shape_clear(
	uint32_t                                      median_bin,
	uint32_t                                    bin_width_mm,
	struct  vl53lb_xc1_shape_char_t                *pxs_char,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape    *pxs_cal);

void vl53lb_xc1_calc_shape_char(
	struct  vl53lb_xc1_hist_avg_t      *phist,
	struct  vl53lb_xc1_shape_char_t    *pshape);

void vl53lb_xc1_calc_shape_log(
	struct  vl53lb_xc1_shape_char_t    *pshape,
	struct  vl53lb_xc1_shape_log_t     *plog);

void vl53lb_xc1_calc_xtalk_leaky_windows(
	struct  vl53lb_xc1_cfg_t       *pcfg,
	struct  vl53lb_xc1_shape_char_t  *pshape,
	struct  vl53lb_xc1_window_t    *pwindow);

int32_t vl53lb_xc1_shape_leaky_fit(
	uint32_t                           x_adjust,
	uint32_t                           window_start,
	uint32_t                           window_end,
	struct  vl53lb_xc1_shape_log_t    *pshape,
	struct  vl53lb_xc1_linreg_data_t  *pdata,
	struct  vl53lb_xc1_linreg_op_t    *pop);

void vl53lb_xc1_update_leaky_init(
	uint32_t                                       idx,
	struct  vl53lb_xc1_linreg_op_t                *pfit,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *pcal);

void vl53lb_xc1_update_leaky_coeff(
	uint32_t                                       idx,
	struct  vl53lb_xc1_linreg_op_t                *pfit,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *pcal);

int32_t vl53lb_xc1_shape_encode(
	struct  vl53lb_xc1_cfg_t          *pcfg,
	struct  vl53lb_xc1_window_t       *pwindow,
	struct  vl53lb_xc1_shape_char_t   *pxs_char,
	struct  vl53lb_xc1_shape_log_t    *pxs_log,
	struct  vl53lb_xc1_linreg_data_t  *pfit_tmp,
	struct  vl53lb_xc1_linreg_op_t    *pfit_op0,
	struct  vl53lb_xc1_linreg_op_t    *pfit_op1,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape    *pcal);

void vl53lb_xc1_shape_decode(
	uint32_t                                        bin_width_mm,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape   *plut,
	struct  vl53lb_xc1_shape_char_t                *pshape);

uint32_t vl53lb_xc1_calc_amb_events_per_bin_frac(
	uint32_t  hist_ambient_counter,
	uint32_t  amb_events_per_bin_scaler);

#ifdef __cplusplus
}
#endif

#endif
