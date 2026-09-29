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
*******************************************************************************/

#include "vl53lb_confidence_target_filter.h"
#include "vl53lb_confidence_target_filter_errors.h"
#include "vl53lb_results_data.h"
#include "vl53lb_confidence_target_filter_version.h"
#include "vl53lb_confidence_target_filter_internal.h"
#include "vl53lb_confidence_target_filter_structs.h"
#include "vl53lb_confidence_target_filter_defs.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"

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

	palgo->config.increment_min = 0U;
	palgo->config.increment_max = 100U;
	palgo->config.increment_offset = 72U;
	palgo->config.base_snr_threshold = 100;

	memset(palgo->threshold_adaptive, 0, sizeof(palgo->threshold_adaptive));

	return status;
}

int32_t vl53lb_confidence_target_filter_set_config(
	struct  vl53lb_confidence_target_filter_dev  *palgo,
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

	if (pinput == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__SET_CONFIG,
			VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	switch (pinput->results.cfg_meta.distance_mode) {
	case VL53LB_DISTANCE_MODE__SHORT:
		palgo->anchor_rules.lhs = 5;
		palgo->anchor_rules.rhs = 30;
		palgo->anchor_rules.search = 5U;
		palgo->anchor_rules.left_start = -palgo->anchor_rules.lhs;
		palgo->anchor_rules.left_end = 5;
		palgo->anchor_rules.right_start = -9;
		palgo->anchor_rules.right_end = 15;
		break;
	case VL53LB_DISTANCE_MODE__MEDIUM:
		palgo->anchor_rules.lhs = 5;
		palgo->anchor_rules.rhs = 18;
		palgo->anchor_rules.search = 3U;
		palgo->anchor_rules.left_start = -palgo->anchor_rules.lhs;
		palgo->anchor_rules.left_end = 5;
		palgo->anchor_rules.right_start = -6;
		palgo->anchor_rules.right_end = 12;
		break;
	case VL53LB_DISTANCE_MODE__LONG:
		palgo->anchor_rules.lhs = 5;
		palgo->anchor_rules.rhs = 14;
		palgo->anchor_rules.search = 2U;
		palgo->anchor_rules.left_start = -palgo->anchor_rules.lhs;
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
	struct vl53lb_hap_algo_input *pdevice,
	struct vl53lb_confidence_target_filter_dev *palgo)
{
	int32_t status = VL53LB_CONFIDENCE_TARGET_FILTER_NO_ERROR;

	uint32_t ambient_noise_sigma = 0U;
	uint32_t lhs_threshold_increment = 0U;
	uint32_t rhs_peak_bin = 0;
	uint32_t rhs_threshold_increment = 0U;
	int32_t lhs_window_start_bin = 0;
	int32_t lhs_window_end_bin = 0;
	int32_t rhs_window_start_bin = 0;
	int32_t rhs_window_end_bin = 0;
	int32_t lhs_bin = 0U;
	int32_t rhs_bin = 0U;
	int32_t histogram_bin = 0;
	uint32_t target_index = 0U;

	struct vl53lb_hap_rng_targets_data *target_results = NULL;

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

	if ((uint32_t)pdevice->results.rtn_targets.no_of_targets >
		(uint32_t)VL53LB_DEF__MAX_TARGETS_PER_ZONE) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__MAIN,
			VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			(uint8_t)0);
		return status;
	}

	target_results = &(pdevice->results.rtn_targets);

	if (pdevice->results.corr.no_of_bins >
		(int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__MAIN,
			VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			(uint8_t)1);
		return status;
	}

	if (pdevice->results.corr.no_of_bins <= 0) {
		status = vl53lb_hap_error_handler(
			VL53LB_CONFIDENCE_TARGET_FILTER_ID,
			VL53LB_CONFIDENCE_TARGET_FILTER_FUNC_ID__MAIN,
			VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			(uint8_t)2);
		return status;
	}

	for (histogram_bin = 0; histogram_bin < pdevice->results.corr.no_of_bins; histogram_bin++) {
		palgo->threshold_adaptive[histogram_bin] = palgo->config.base_snr_threshold;
		VL53LB_HAP_LOGD(
			"Set default adaptive threshold at idx %d to %d\n",
			histogram_bin, palgo->threshold_adaptive[histogram_bin]);
	}

	palgo->temp_ffp1.u32_value = pdevice->results.corr.amb;
	palgo->temp_ffp1.frac_bits = 0U;
	vl53lb_maths_ffp_sqrt_u32(&(palgo->temp_ffp1), &(palgo->temp_ffp2));

	ambient_noise_sigma = palgo->temp_ffp2.u32_value;

	if (ambient_noise_sigma < 1U) {
		ambient_noise_sigma = 1U;
	}

	if ((palgo->anchor_rules.lhs >= 0) &&
		(palgo->anchor_rules.lhs < pdevice->results.corr.no_of_bins)) {
		if (pdevice->results.corr.data[palgo->anchor_rules.lhs] <
				pdevice->results.corr.amb) {
			lhs_threshold_increment = 0U;
			VL53LB_HAP_LOGD("Modifier LHS is negative, set to 0\n");
		}
		else {

			lhs_threshold_increment =

					pdevice->results.corr.data[palgo->anchor_rules.lhs] -

					pdevice->results.corr.amb;
		}
		if ((lhs_threshold_increment < palgo->config.increment_min) ||
			(lhs_threshold_increment == 0)) {
			if (palgo->config.increment_min > 0U) {
				lhs_threshold_increment = palgo->config.increment_min;
			}
			else {
				lhs_threshold_increment = 0;
			}
			VL53LB_HAP_LOGD("Modifier LHS is negative, set to 0\n");
		}
		else {

			lhs_threshold_increment = lhs_threshold_increment << 1U;

			lhs_threshold_increment = lhs_threshold_increment << 4U;

			lhs_threshold_increment = lhs_threshold_increment /

				ambient_noise_sigma;

			lhs_threshold_increment = lhs_threshold_increment -
				palgo->config.increment_offset;

			if (lhs_threshold_increment < palgo->config.increment_min) {
				lhs_threshold_increment = palgo->config.increment_min;
			}

			if (lhs_threshold_increment > palgo->config.increment_max) {
				lhs_threshold_increment = palgo->config.increment_max;
				VL53LB_HAP_LOGD(
					"Modifier LHS is above max, set to max\n");
			}
		}
	}

	rhs_peak_bin = vl53lb_confidence_target_filter_find_rhs_max(
		pdevice->results.corr.data, palgo->anchor_rules.rhs,
		palgo->anchor_rules.search, pdevice->results.corr.no_of_bins);

	if (pdevice->results.corr.data[rhs_peak_bin] <
			pdevice->results.corr.amb) {
		rhs_threshold_increment = 0;
		VL53LB_HAP_LOGD("Modifier RHS is negative, set to 0\n");
	}
	else {

		rhs_threshold_increment =

			pdevice->results.corr.data[rhs_peak_bin] -

			pdevice->results.corr.amb;
	}

	if ((rhs_threshold_increment < palgo->config.increment_min) ||
		(rhs_threshold_increment == 0)) {
		if (palgo->config.increment_min > 0U) {
			rhs_threshold_increment = palgo->config.increment_min;
		}
		else {
			rhs_threshold_increment = 0U;
			VL53LB_HAP_LOGD("Modifier RHS is negative, set to 0\n");
		}
	}
	else {

		rhs_threshold_increment = rhs_threshold_increment << 1U;

		rhs_threshold_increment = rhs_threshold_increment << 4U;

		rhs_threshold_increment = rhs_threshold_increment /
			ambient_noise_sigma;

		rhs_threshold_increment = rhs_threshold_increment -
			palgo->config.increment_offset;

		if (rhs_threshold_increment < palgo->config.increment_min) {
			rhs_threshold_increment = palgo->config.increment_min;
		}

		if (rhs_threshold_increment > palgo->config.increment_max) {
			rhs_threshold_increment = palgo->config.increment_max;
			VL53LB_HAP_LOGD(
				"Modifier RHS is above max, set to max\n");
		}
	}

	lhs_window_start_bin =
		palgo->anchor_rules.lhs + palgo->anchor_rules.left_start;
	lhs_window_end_bin =
		palgo->anchor_rules.lhs + palgo->anchor_rules.left_end;
	if (lhs_window_start_bin < 0) {
		lhs_window_start_bin = 0;
		VL53LB_HAP_LOGD(
			"LHS idx start is below 0, set to 0\n");
	}
	if (lhs_window_end_bin >  pdevice->results.corr.no_of_bins) {
		lhs_window_end_bin = pdevice->results.corr.no_of_bins;
		VL53LB_HAP_LOGD(
			"LHS idx end is above max bins, set to max bins\n");
	}

	for (lhs_bin = lhs_window_start_bin; lhs_bin < lhs_window_end_bin; lhs_bin++) {
		palgo->threshold_adaptive[lhs_bin] =
			(int32_t)lhs_threshold_increment +
				palgo->config.base_snr_threshold;
		VL53LB_HAP_LOGD(
			"Set adaptive threshold at idx %d to %d\n",
			lhs_bin, palgo->threshold_adaptive[lhs_bin]);
	}

	rhs_window_start_bin = (int32_t)rhs_peak_bin + palgo->anchor_rules.right_start;
	rhs_window_end_bin = (int32_t)rhs_peak_bin + palgo->anchor_rules.right_end;
	if (rhs_window_start_bin < 0) {
		rhs_window_start_bin = 0;
		VL53LB_HAP_LOGD(
			"RHS idx start is below 0, set to 0\n");
	}
	if (rhs_window_end_bin > pdevice->results.corr.no_of_bins) {
		rhs_window_end_bin = pdevice->results.corr.no_of_bins;
		VL53LB_HAP_LOGD(
			"RHS idx end is above max bins, set to max bins\n");
	}

	for (rhs_bin = rhs_window_start_bin; rhs_bin < rhs_window_end_bin; rhs_bin++) {
		palgo->threshold_adaptive[rhs_bin] = (int32_t)rhs_threshold_increment +
			palgo->config.base_snr_threshold;
		VL53LB_HAP_LOGD(
			"Set adaptive threshold at idx %d to %d\n",
			rhs_bin, palgo->threshold_adaptive[rhs_bin]);
	}

	for (target_index = 0U;
		target_index < target_results->no_of_targets;
		target_index++) {
		int32_t target_peak_bin =
			target_results->targets[target_index].corr.peak_location;
		int32_t adaptive_snr_threshold = 0;

		if ((target_peak_bin < 0) ||
			(target_peak_bin >=
				pdevice->results.corr.no_of_bins)) {
			VL53LB_HAP_LOGD(
				"tgt %d has invalid peak loc %d, skip filtering\n",
				target_index, target_peak_bin);
			continue;
		}

		adaptive_snr_threshold =
			palgo->threshold_adaptive[target_peak_bin];

		if (target_results->targets[target_index].corr.peak_snr <
			(uint32_t)adaptive_snr_threshold) {
			target_results->targets[target_index].range.target_status =
				VL53LB_TARGET_STATUS__INVALID_SNR_FAIL_GROUND_BOUNCE;

			VL53LB_HAP_LOGD(
				"tgt %d with peak loc %d peak SNR %u invalid\n",
				target_index, target_peak_bin,
				target_results->targets[target_index].corr.peak_snr,
				adaptive_snr_threshold);
		}
	}
	return status;
}
