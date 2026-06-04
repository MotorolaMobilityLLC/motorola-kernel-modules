/*******************************************************************************
* @file    vl53lb_hip_xmon_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xmon_errors.h"
#include "vl53lb_hip_xmon_internal.h"

void vl53lb_hip_xmon_accum_clear(
	struct vl53lb_hip_xmon_accum  *pdata)
{

	memset(
		pdata,
		0U,
		sizeof(struct vl53lb_hip_xmon_accum));
}

void vl53lb_hip_xmon_calc_xmon_rate_datum(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hip_xmon_cfg			         *pcfg,
	struct  vl53lb_hip_xmon_ip                   *pip)
{

	uint32_t cal_rate    = pcal->mcps_per_spad_default;
	uint64_t rate_scaler = (uint64_t)pcfg->cal_rate_margin_scaler;
	uint64_t rate_datum  = 0U;

	cal_rate =
		(cal_rate > pcfg->cal_rate_margin_mcps_per_spad) ?
		(cal_rate - pcfg->cal_rate_margin_mcps_per_spad) : 0U;

	rate_datum  = (uint64_t)cal_rate << 12U;
	rate_datum += (rate_scaler >> 1U);
	rate_datum =
		(rate_scaler > 0U) ?
		(VL53LB_DIV_64D64_64(rate_datum, rate_scaler)) : 0U;

	pip->xmon_rate_datum = (uint32_t)rate_datum;
	pip->xmon_status_init_en = 1U;
}

uint32_t vl53lb_hip_xmon_calc_rate_per_spad(
	uint32_t events,
	uint32_t duration_us,
	uint32_t effective_spad_count,
	uint32_t rate_gain_corr_factor,
	uint32_t frac_bits)
{

	uint32_t rate_mcps = 0U;
	uint32_t rate_mcps_scaled = 0U;
	uint32_t rate_mcps_per_spad = 0U;

	rate_mcps =
		vl53lb_hip_maths_rate_mcps_24bit(
			events,
			duration_us,
			frac_bits);

	rate_mcps_scaled =
		VL53LB_MUL_32X32_32(
			rate_mcps,
			rate_gain_corr_factor,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	if (rate_mcps_scaled > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_scaled = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate MCPS above max, clamped to max\n");
	}

	rate_mcps_per_spad =
		vl53lb_hip_maths_rate_mcps_per_spad(
			rate_mcps_scaled,
			effective_spad_count);

	if (rate_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		rate_mcps_per_spad = VL53LB_DEF__HIP_24B_RATE_MCPS__MAX;
		VL53LB_HAP_LOGD(
			"Rate MCPS per SPAD above max, clamped to max\n");
	}

	return rate_mcps_per_spad;
}
