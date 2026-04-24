/*******************************************************************************
* @file    vl53lb_confidence_target_filter.c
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

#include "vl53lb_confidence_target_filter_errors.h"
#include "vl53lb_maths.h"
#include "vl53lb_results_data.h"
#include "vl53lb_confidence_target_filter_version.h"
#include "vl53lb_confidence_target_filter_internal.h"
#include "vl53lb_confidence_target_filter_structs.h"
#include "vl53lb_confidence_target_filter_defs.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_maths_macros.h"

int32_t vl53lb_confidence_target_filter_get_version(
	struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_CONFIDENCE_TARGET_FILTER_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__VERSION,
			VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_CONFIDENCE_TARGET_FILTER_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_CONFIDENCE_TARGET_FILTER_DEF__VERSION__MINOR;
	pversion->build = VL53LB_CONFIDENCE_TARGET_FILTER_DEF__VERSION__BUILD;
	pversion->revision =
		VL53LB_CONFIDENCE_TARGET_FILTER_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_confidence_target_filter_set_defaults(
	struct  vl53lb_confidence_target_filter_dev  *palgo)
{
	int32_t status = VL53LB_CONFIDENCE_TARGET_FILTER_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__SET_DEFAULTS,
			VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	palgo->config.min = 0;
	palgo->config.max = 100;
	palgo->config.offset = 72;
	palgo->config.threshold = 100;

	memset(palgo->threshold_adaptive, 0, sizeof(palgo->threshold_adaptive));

	return status;
}

int32_t vl53lb_confidence_target_filter_set_config(
	struct vl53lb_confidence_target_filter_dev  *palgo,
	struct vl53lb_hap_algo_input *pinput)
{
	int32_t status = VL53LB_CONFIDENCE_TARGET_FILTER_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__SET_CONFIG,
			VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	switch (pinput->results.cfg_meta.distance_mode) {
	case VL53LB_DISTANCE_MODE__SHORT:
		palgo->anchor_rules.lhs = 5;
		palgo->anchor_rules.rhs = 30;
		palgo->anchor_rules.search = 5U;
		palgo->anchor_rules.left_start = -3;
		palgo->anchor_rules.left_end = 5;
		palgo->anchor_rules.right_start = -9;
		palgo->anchor_rules.right_end = 15;
		break;
	case VL53LB_DISTANCE_MODE__MEDIUM:
		palgo->anchor_rules.lhs = 5;
		palgo->anchor_rules.rhs = 18;
		palgo->anchor_rules.search = 3U;
		palgo->anchor_rules.left_start = -3;
		palgo->anchor_rules.left_end = 5;
		palgo->anchor_rules.right_start = -6;
		palgo->anchor_rules.right_end = 12;
		break;
	case VL53LB_DISTANCE_MODE__LONG:
		palgo->anchor_rules.lhs = 5;
		palgo->anchor_rules.rhs = 14;
		palgo->anchor_rules.search = 2U;
		palgo->anchor_rules.left_start = -3;
		palgo->anchor_rules.left_end = 5;
		palgo->anchor_rules.right_start = -3;
		palgo->anchor_rules.right_end = 7;
		break;
	default:
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__SET_CONFIG,
			VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			(uint8_t)0);
		break;
	}

	return status;
}

int32_t vl53lb_confidence_target_filter(
	struct vl53lb_hap_algo_input			*pdevice,
	struct vl53lb_confidence_target_filter_dev	*palgo)
{
	int32_t status = VL53LB_CONFIDENCE_TARGET_FILTER_NO_ERROR;

	uint32_t ambient_sigma = 0U;
	int32_t modifier_lhs = 0;
	int32_t rhs_max = 0;
	int32_t modifier_rhs = 0;
	int32_t lhs_idx_start = 0;
	int32_t lhs_idx_end = 0;
	int32_t rhs_idx_start = 0;
	int32_t rhs_idx_end = 0;
	int32_t idx_lhs = 0U;
	int32_t idx_rhs = 0U;
	uint32_t idx_bin = 0U;
	uint32_t idx_target = 0U;

	struct vl53lb_hap_rng_targets_data *ptarget = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__MAIN,
			VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__MAIN,
			VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	ptarget = &(pdevice->results.rtn_targets);

	for (idx_bin = 0U; idx_bin < VL53LB_DEF__HIP_HIST_MAX_BINS; idx_bin++) {
		palgo->threshold_adaptive[idx_bin] = palgo->config.threshold;
		VL53LB_HAP_LOGD(
			"Set default adaptive threshold at idx %d to %d\n",
			idx_bin, palgo->threshold_adaptive[idx_bin]);
	}

	palgo->temp_ffp1.u32_value = pdevice->results.corr.amb;
	palgo->temp_ffp1.frac_bits = 0U;
	vl53lb_maths_ffp_sqrt_u32(&(palgo->temp_ffp1), &(palgo->temp_ffp2));

	ambient_sigma = palgo->temp_ffp2.u32_value;

	if (ambient_sigma == 0U) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__MAIN,
			VL53LB_CONFIDENCE_TARGET_FILTER_ZERO_DIV,
			(uint8_t)0);
		return status;
	}

	modifier_lhs =

		(int32_t) pdevice->results.corr.data[palgo->anchor_rules.lhs] -

		(int32_t) pdevice->results.corr.amb;
	if ((modifier_lhs < palgo->config.min) || (modifier_lhs < 0)) {
		modifier_lhs = 0;
		VL53LB_HAP_LOGD("Modifier LHS is negative, set to 0\n");
	} else {

		modifier_lhs = modifier_lhs << 1U;

		modifier_lhs = modifier_lhs << 4U;

		modifier_lhs = modifier_lhs / (int32_t)ambient_sigma;

		modifier_lhs = modifier_lhs - palgo->config.offset;

		if (modifier_lhs > palgo->config.max) {
			modifier_lhs = palgo->config.max;
			VL53LB_HAP_LOGD(
				"Modifier LHS is above max, set to max\n");
		}
	}

	rhs_max = vl53lb_confidence_target_filter_find_rhs_max(
		pdevice->results.corr.data, palgo->anchor_rules.rhs,
		palgo->anchor_rules.search);

	modifier_rhs = (int32_t)pdevice->results.corr.data[rhs_max] -

			(int32_t)pdevice->results.corr.amb;
	if ((modifier_rhs < palgo->config.min) || (modifier_rhs < 0)) {
		modifier_rhs = 0;
		VL53LB_HAP_LOGD("Modifier RHS is negative, set to 0\n");
	} else {

		modifier_rhs = modifier_rhs << 1U;

		modifier_rhs = modifier_rhs << 4U;

		modifier_rhs = modifier_rhs / (int32_t)ambient_sigma;

		modifier_rhs = modifier_rhs - palgo->config.offset;

		if (modifier_rhs > palgo->config.max) {
			modifier_rhs = palgo->config.max;
			VL53LB_HAP_LOGD(
				"Modifier RHS is above max, set to max\n");
		}
	}

	lhs_idx_start =
		palgo->anchor_rules.lhs + palgo->anchor_rules.left_start;
	lhs_idx_end = palgo->anchor_rules.lhs + palgo->anchor_rules.left_end;
	if (lhs_idx_end > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) {
		lhs_idx_end = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;
		VL53LB_HAP_LOGD(
			"LHS idx end is above max bins, set to max bins\n");
	}
	for (idx_lhs = lhs_idx_start; idx_lhs < lhs_idx_end; idx_lhs++) {
		palgo->threshold_adaptive[idx_lhs] = modifier_lhs +
							palgo->config.threshold;
		VL53LB_HAP_LOGD(
			"Set adaptive threshold at idx %d to %d\n",
			idx_lhs, palgo->threshold_adaptive[idx_lhs]);
	}

	rhs_idx_start = rhs_max + palgo->anchor_rules.right_start;
	rhs_idx_end = rhs_max + palgo->anchor_rules.right_end;
	if (rhs_idx_end > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) {
		rhs_idx_end = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;
		VL53LB_HAP_LOGD(
			"RHS idx end is above max bins, set to max bins\n");
	}

	for (idx_rhs = rhs_idx_start; idx_rhs < rhs_idx_end; idx_rhs++) {
		palgo->threshold_adaptive[idx_rhs] = modifier_rhs +
			palgo->config.threshold;
		VL53LB_HAP_LOGD(
			"Set adaptive threshold at idx %d to %d\n",
			idx_rhs, palgo->threshold_adaptive[idx_rhs]);
	}

	for (idx_target = 0; idx_target < ptarget->no_of_targets; idx_target++) {
		int32_t bin_idx =
			ptarget->targets[idx_target].corr.peak_location;
		int32_t snr_limit = palgo->threshold_adaptive[bin_idx];

		if (ptarget->targets[idx_target].corr.peak_snr <
							(uint32_t)snr_limit) {
			ptarget->targets[idx_target].range.target_status =
				VL53LB_TARGET_STATUS__INVALID_SNR_FAIL_GROUND_BOUNCE;

			VL53LB_HAP_LOGD(
				"tgt %d with peak loc %d peak SNR %u invalid\n",
				idx_target, bin_idx,
				ptarget->targets[idx_target].corr.peak_snr,
				snr_limit);
		}
	}
	return status;
}
