/*******************************************************************************
* @file    vl53lb_td_internal.h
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

#ifndef __VL53LB_TD_INTERNAL_H__
#define __VL53LB_TD_INTERNAL_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_td_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_td_set_cfg_defaults(
	struct  vl53lb_td_cfg_t  *pcfg);

int32_t vl53lb_td_check_input(
	uint32_t                        timing__req_tint_us,
	const struct  vl53lb_hap_algo_input  *pdevice,
	const struct  vl53lb_td_dev_t        *palgo);

void vl53lb_td_calc_timing(
	const struct vl53lb_hap_device_cfg   *pdevice_cfg,
	struct  vl53lb_td_timing_t      *ptiming);

void vl53lb_td_calc_bin_width_mm(
	const struct  vl53lb_hap_device_cfg   *pdevice_cfg,
	struct  vl53lb_td_timing_t      *ptiming);

void vl53lb_td_calc_wrap_distance(
	const struct  vl53lb_td_cfg_t      *palgo_cfg,
	const struct  vl53lb_td_timing_t   *ptiming,
	struct  vl53lb_td_distance_t *pdistance);

void vl53lb_td_calc_cal_rate_scaler(
	struct  vl53lb_hap_calibration_offset  *pcal_off,
	struct  vl53lb_td_cfg_t                *palgo_cfg,
	struct  vl53lb_td_distance_t           *pdistance,
	struct  vl53lb_td_int_t                *pint);

int32_t vl53lb_td_calc_sig_events_scaler(
	uint32_t                          dss_max_light_effective_spads,
	struct  vl53lb_hap_device_cfg    *pdevice_cfg,
	struct  vl53lb_td_cfg_t          *palgo_cfg,
 	struct  vl53lb_td_timing_t       *ptiming,
	struct  vl53lb_td_ffp_t          *pffp,
	struct  vl53lb_td_int_t          *pint);

int32_t vl53lb_td_set_cal_rate(
	uint32_t                                  timing__cal_select,
	struct  vl53lb_hap_calibration_offset    *pcal,
	struct  vl53lb_td_int_t                  *pint);

int32_t vl53lb_td_calc_sig_events(
	struct  vl53lb_td_int_t          *pint,
	struct  vl53lb_td_events_t       *pevents);

int32_t vl53lb_td_calc_tidther_max(
	const struct  vl53lb_hap_device_cfg   *pdevice_cfg,
	struct  vl53lb_td_cfg_t         *palgo_cfg,
	const struct  vl53lb_td_timing_t      *ptiming,
	struct  vl53lb_td_events_t      *pevents,
	struct  vl53lb_td_ffp_t         *pffp_tmp,
	struct  vl53lb_td_tmp_t         *ptd_tmp,
	struct  vl53lb_td_op_t          *pop);

void vl53lb_td_calc_vcsel_shot_avg(
	const struct  vl53lb_td_timing_t      *ptiming,
	struct  vl53lb_td_op_t          *pop);

#ifdef __cplusplus
}
#endif

#endif
