// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/*
 * vl53lb_xc1_checkers.c - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#include "vl53lb_maths.h"
#include "vl53lb_maths_limits.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_maths_defs.h"

#include "vl53lb_xc1_errors.h"
#include "vl53lb_xc1_defs.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xc1_maths_defs.h"
#include "vl53lb_xc1_maths.h"
#include "vl53lb_xc1_checkers.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_xc1_check_algo_config(
	uint8_t  func_id,
	struct  vl53lb_xc1_cfg_t  *pdata)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  value_off = VL53LB_XC1_CHECK_GROUP_ALGO_CFG_OFF;

	if (pdata == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			VL53LB_HAP_NULL_PTR,
			value_off);
		return status;
	}

	if ((pdata->cfg__mode != VL53LB_XTALK_CAL_MODE__RATE_ONLY) &&
		(pdata->cfg__mode != VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 1U);
		return status;
	}

	if ((pdata->cfg__rate_fractional_bits < VL53LB_DEF__XC1_CFG_RATE_FRAC_BITS__MIN) ||
		(pdata->cfg__rate_fractional_bits > VL53LB_DEF__XC1_CFG_RATE_FRAC_BITS__MAX)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 2U);
		return status;
	}

	if ((pdata->cfg__rate_scaler < VL53LB_DEF__XC1_CFG_RATE_SCALER__MIN) ||
		(pdata->cfg__rate_scaler > VL53LB_DEF__XC1_CFG_RATE_SCALER__MAX)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 3U);
		return status;
	}

	if (pdata->cfg__rate_margin_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 4U);
		return status;
	}

	if (pdata->cfg__rate_max_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 5U);
		return status;
	}

	if (pdata->cfg__rate_min_mcps_per_spad > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 6U);
		return status;
	}

	if ((pdata->cfg__shape_lut_size < VL53LB_DEF__XC1_CFG_SHAPE_LUT_SIZE__MIN) ||
		(pdata->cfg__shape_lut_size > VL53LB_DEF__XC1_CFG_SHAPE_LUT_SIZE__MAX)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 7U);
		return status;
	}

	if ((pdata->cfg__shape_median_bin > VL53LB_DEF__XC1_CFG_SHAPE_MEDIAN_BIN__MAX)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			value_off + 8U);
		return status;
	}

	return status;
}

int32_t vl53lb_xc1_check_algo_input(
	uint8_t  func_id,
	struct  vl53lb_xc1_ip_t  *pdata)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  value_off = VL53LB_XC1_CHECK_GROUP_ALGO_INPUT_OFF;

	if (pdata == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			value_off);
		return status;
	}

	if (pdata->cal__distance_mm < 1) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			value_off + 1U);
		return status;
	}

	if (pdata->cal__reflectance_pc < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			value_off + 2U);
		return status;
	}

	return status;
}

int32_t vl53lb_xc1_check_algo_timing(
	uint8_t  func_id,
	struct  vl53lb_xc1_timing_t  *pdata)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  value_off = VL53LB_XC1_CHECK_GROUP_ALGO_TIMING_OFF;

	if (pdata == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			value_off);
		return status;
	}

	if ((pdata->effective_bins_per_pclk != 4U) &&
		(pdata->effective_bins_per_pclk != 8U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			value_off + 1U);
		return status;
	}

	if ((pdata->tactive_pclks != 16U) &&
		(pdata->tactive_pclks != 32U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			value_off + 2U);
		return status;
	}

	if (pdata->distance_mode > VL53LB_DISTANCE_MODE__EXTENDED) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DISTANCE_MODE,
			value_off + 3U);
		return status;
	}

	if (pdata->bin_width_mm < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_BIN_WIDTH_MM_IS_ZERO,
			value_off + 4U);
		return status;
	}

	if (pdata->bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO,
			value_off + 5U);
		return status;
	}

	if (pdata->amb_events_per_bin_scaler < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_AMB_EVENTS_PER_BIN_SCALER_IS_ZERO,
			value_off + 6U);
		return status;
	}

	return status;
}

int32_t vl53lb_xc1_check_device_config(
	uint8_t  func_id,
	struct  vl53lb_hap_device_cfg  *pcfg)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  value_off = VL53LB_XC1_CHECK_GROUP_DEVICE_CFG_OFF;

	if (pcfg == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			value_off);
		return status;
	}

	if ((pcfg->vcsel_timing.tactive != 15U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CFG_PARM,
			value_off + 1U);
		return status;
	}

	if (pcfg->vcsel_timing.histo_bin_width > 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CFG_PARM,
			value_off + 2U);
		return status;
	}

	if (pcfg->phasecal.update_ctrl != 0U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CFG_PARM,
			value_off + 3U);
		return status;
	}

	if ((pcfg->pll_freq.req_pll_freq_mhz < (300U << 6U)) ||
		(pcfg->pll_freq.req_pll_freq_mhz > (1000U << 6U))) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_INVALID_DEVICE_CFG_PARM,
			value_off + 4U);
		return status;
	}

	return status;
}

int32_t vl53lb_xc1_check_device_results(
	uint8_t  func_id,
	struct  vl53lb_hap_device_results  *presults)
{
	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  value_off = VL53LB_XC1_CHECK_GROUP_DEVICE_RESULTS_OFF;

	if (presults == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			value_off);
		return status;
	}

	if (presults->hist_meta.bin_width_mm < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_BIN_WIDTH_MM_IS_ZERO,
			value_off + 1U);
		return status;
	}

	if (presults->hist_meta.bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO,
			value_off + 2U);
		return status;
	}

	if (presults->hist_meta.amb_events_per_bin_scaler < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_AMB_EVENTS_PER_BIN_SCALER_IS_ZERO,
			value_off + 3U);
		return status;
	}

	if (presults->rtn_channel.effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			func_id,
			(uint8_t)VL53LB_HAP_ERROR_RTN_EFFECTIVE_SPADS_IS_ZERO,
			value_off + 4U);
		return status;
	}

	return status;
}
