/*******************************************************************************
* @file    vl53lb_med_dmax_internal.h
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

#ifndef __VL53LB_MED_DMAX_INTERNAL_H__
#define __VL53LB_MED_DMAX_INTERNAL_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_med_dmax_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t vl53lb_dmax_align_frac_bits(
	uint32_t    ip_value,
	uint32_t    ip_frac_bits,
	uint32_t    op_frac_bits);

int32_t vl53lb_dmax_calc_dss_effective_spad_count(
	const struct  vl53lb_hap_device_cfg             *pdevice_cfg,
	const struct  vl53lb_hap_calibration_dss        *pcal,
	const struct  vl53lb_med_dmax_cfg               *palgo_cfg,
	const struct  vl53lb_med_dmax_ip                *pip,
	const struct  vl53lb_med_dmax_amb_rate          *pamb,
	struct  vl53lb_med_dmax_dss_int           *pint,
	struct  vl53lb_med_dmax_dss_op            *pop);

void vl53lb_dmax_calc_wrap_dmax_mm(
	const struct  vl53lb_hap_device_cfg          *pdevice_cfg,
	const struct  vl53lb_hap_device_results      *presults,
	const struct  vl53lb_med_dmax_cfg            *palgo_cfg,
	struct  vl53lb_med_dmax_wrap_int       *pint,
	struct  vl53lb_med_dmax_op             *pop);

int32_t vl53lb_dmax_calc_amb_rate_mcps_per_spad(
	struct  vl53lb_hap_device_results  *presults,
	const struct  vl53lb_med_dmax_cfg        *pcfg,
	struct  vl53lb_med_dmax_ffp        *pffp,
	struct  vl53lb_med_dmax_amb_rate   *prate);

void vl53lb_dmax_calc_cal_rate_scaler(
	struct  vl53lb_hap_calibration_offset  *pcal,
	struct  vl53lb_med_dmax_cfg            *pcfg,
	struct  vl53lb_med_dmax_amb_int        *pint);

int32_t vl53lb_dmax_calc_sig_events_scaler(
	struct  vl53lb_hap_device_results     *presults,
	struct  vl53lb_med_dmax_ffp           *pffp,
	struct  vl53lb_med_dmax_dss_op        *pdss,
	struct  vl53lb_med_dmax_amb_int       *pint);

int32_t vl53lb_dmax_calc_sig_events_1m(
	struct  vl53lb_med_dmax_amb_int      *pint,
	struct  vl53lb_med_dmax_events       *pevents);

int32_t vl53lb_dmax_calc_amb_events_scaler(
	struct  vl53lb_hap_device_results    *presults,
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_ip           *pip,
	struct  vl53lb_med_dmax_dss_op       *pdss,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_amb_int      *pint);

int32_t vl53lb_dmax_calc_amb_events(
	struct  vl53lb_med_dmax_amb_rate     *prate,
	struct  vl53lb_med_dmax_amb_int      *pint,
	const struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_events       *pevents);

int32_t vl53lb_dmax_calc_dcr_events_scaler(
	struct  vl53lb_hap_device_results    *presults,
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_dss_op       *pdss,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_amb_int      *pint);

int32_t vl53lb_dmax_calc_dcr_events(
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_ip           *pip,
	struct  vl53lb_med_dmax_amb_rate     *prate,
	struct  vl53lb_med_dmax_amb_int      *pint,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_events       *pevents);

int32_t vl53lb_dmax_calc_amb_dmax_mm(
	struct  vl53lb_hap_device_cfg        *pdevice_cfg,
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_events       *pevents,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_amb_int      *pint,
	struct  vl53lb_med_dmax_op           *pop);

void vl53lb_calc_system_dmax(
	struct  vl53lb_med_dmax_op  *palgo_op);

#ifdef __cplusplus
}
#endif

#endif
