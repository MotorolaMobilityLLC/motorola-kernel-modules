/*******************************************************************************
* @file    vl53lb_populate_results.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_populate_results_errors.h"
#include "vl53lb_maths.h"
#include "vl53lb_results_data.h"
#include "vl53lb_populate_results.h"
#include "vl53lb_populate_results_version.h"
#include "vl53lb_populate_results_internal.h"
#include "vl53lb_populate_results_structs.h"
#include "vl53lb_populate_results_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_platform_log.h"

static uint32_t vl53lb_pop_results_target_status_filter(
	uint32_t *status_array,
	uint32_t target_status);

int32_t vl53lb_populate_results_get_version(struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_POPULATE_RESULTS_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_POPULATE_RESULTS_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_POPULATE_RESULTS_DEF__VERSION__MINOR;
	pversion->build = VL53LB_POPULATE_RESULTS_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_POPULATE_RESULTS_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_populate_results_set_defaults(
	struct  vl53lb_populate_results_dev  *palgo)
{
	int32_t status = VL53LB_POPULATE_RESULTS_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	palgo->sigma_coef = VL53LB_POPULATE_RESULTS_SIGMA_COEF_DEFAULT;

	palgo->preset = VL53LB_POPULATE_RESULTS_PRESET_ID_1;

	status = vl53lb_populate_results_set_preset(palgo, palgo->preset);

	return status;
}

int32_t vl53lb_populate_results_set_preset(
	struct  vl53lb_populate_results_dev  *palgo,
	uint32_t preset)
{
	int32_t status = VL53LB_POPULATE_RESULTS_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	switch (preset) {
	case VL53LB_POPULATE_RESULTS_PRESET_ID_0:
		{
			int32_t tmp[] = VL53LB_POPULATE_RESULTS_PRESET_0;

			memcpy(palgo->status_array, tmp, sizeof(tmp));
			palgo->preset = preset;
		}
		break;
	case VL53LB_POPULATE_RESULTS_PRESET_ID_1:
		{
			int32_t tmp[] = VL53LB_POPULATE_RESULTS_PRESET_1;

			memcpy(palgo->status_array, tmp, sizeof(tmp));
			palgo->preset = preset;
		}
		break;
	case VL53LB_POPULATE_RESULTS_PRESET_ID_2:
		{
			int32_t tmp[] = VL53LB_POPULATE_RESULTS_PRESET_2;

			memcpy(palgo->status_array, tmp, sizeof(tmp));
			palgo->preset = preset;
		}
		break;
	case VL53LB_POPULATE_RESULTS_PRESET_ID_3:
		{
			int32_t tmp[] = VL53LB_POPULATE_RESULTS_PRESET_3;

			memcpy(palgo->status_array, tmp, sizeof(tmp));
			palgo->preset = preset;
		}
		break;
	default:
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			(uint8_t)0U);
		break;
	}

	return status;
}

int32_t vl53lb_populate_results(
	struct vl53lb_hap_algo_input		*pdevice,
	struct vl53lb_populate_results_dev	*palgo,
	struct vl53lb_results_data		*presults)
{
	int32_t status = VL53LB_POPULATE_RESULTS_NO_ERROR;
	uint32_t index = 0U;
	uint32_t t_index = 0U;

	uint32_t filled_target_count = 0U;
	uint32_t high_reflectance_flag = 0U;
	struct vl53lb_results_targets_data *ptarget = NULL;
	struct vl53lb_hap_rng_targets_data *prtn_targets = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	if (presults == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_POPULATE_RESULTS_ID,
			(uint8_t)VL53LB_POPULATE_RESULTS_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	ptarget = &presults->targets;
	prtn_targets = &pdevice->results.rtn_targets;

	presults->meta.status.bytes = pdevice->results.rng_meta.status.bytes;
	presults->meta.error_code = pdevice->results.rng_meta.error_code;
	presults->meta.warn_code = pdevice->results.rng_meta.warn_code;
	presults->meta.stream_count = pdevice->results.rng_meta.stream_count;
	presults->meta.time_stamp_start =
		pdevice->results.rng_meta.time_stamp_start;
	presults->meta.time_stamp_end =
		pdevice->results.rng_meta.time_stamp_end;
	presults->meta.time_stamp_freq =
		pdevice->results.rng_meta.time_stamp_freq;
	presults->meta.silicon_temperature_degc_start =
		pdevice->results.rng_meta.silicon_temperature_degc_start;
	presults->meta.silicon_temperature_degc_end =
		pdevice->results.rng_meta.silicon_temperature_degc_end;

	presults->xtalk.xtalk_monitor_mcps_per_spad =
		pdevice->results.rng_xtalk.xtalk_monitor_mcps_per_spad;
	presults->xtalk.xtalk_monitor_mcps_per_spad_sigma =
		pdevice->results.rng_xtalk.xtalk_monitor_mcps_per_spad_sigma;
	presults->xtalk.xtalk_monitor_location =
		pdevice->results.rng_xtalk.xtalk_monitor_location;
	presults->xtalk.xtalk_monitor_changed_flag =
		pdevice->results.rng_xtalk.xtalk_monitor_change_flag;
	presults->xtalk.xtalk_applied_mcps_per_spad =
		pdevice->results.rng_xtalk.xtalk_applied_mcps_per_spad;
	presults->xtalk.xtalk_rate_fractional_bits =
		pdevice->results.rng_xtalk.xtalk_rate_fractional_bits;
	presults->xtalk.xtalk_monitor_status =
		pdevice->results.rng_xtalk.xtalk_monitor_status;

	presults->common.rate_fractional_bits =
		pdevice->results.rng_common.rate_fractional_bits;

	presults->channel.amb_rate_mcps_per_spad =
		pdevice->results.rtn_channel.amb_rate_mcps_per_spad;
	presults->channel.effective_spad_count =
		pdevice->results.rtn_channel.effective_spad_count;

	ptarget->max_targets = VL53LB_TARGETS_PER_ZONE;

	ptarget->median_range_src = prtn_targets->median_range_src;

	if (prtn_targets->no_of_targets == 0U) {
		VL53LB_HAP_LOGD("No target detected - returning clean\n");
		memset(ptarget->targets, 0, sizeof(struct vl53lb_results_target_data));
		return status;
	}

	for (index = 0U; ((index < prtn_targets->no_of_targets) &&
			  (t_index < VL53LB_TARGETS_PER_ZONE)); index++) {
		uint32_t target_status =
			prtn_targets->targets[index].range.target_status;
		uint32_t filter_target =
			vl53lb_pop_results_target_status_filter(
					palgo->status_array, target_status);

		if((VL53LB_POPULATE_RESULTS_SKIP_AFTER_HIGH_REFLECTANCE) &&
			(high_reflectance_flag == 1U)) {
			filter_target = 1U;
			VL53LB_HAP_LOGD(
				"Skipping due to previous high reflectance target\n");
		}

		if (filter_target == 1U) {
			VL53LB_HAP_LOGD(
				"Skipping target %u with status %u\n",
				index,
				target_status);
			continue;
		}
		ptarget->targets[t_index].peak_rate_mcps_per_spad =
			prtn_targets->targets[index].range.peak_rate_mcps_per_spad;
		ptarget->targets[t_index].median_range_snr =
			prtn_targets->targets[index].range.median_range_snr;
		ptarget->targets[t_index].median_sigma_mm =
			prtn_targets->targets[index].range.median_sigma_mm;
		ptarget->targets[t_index].median_range_mm =
			prtn_targets->targets[index].range.median_range_mm;
		ptarget->targets[t_index].target_reflectance_pc =
			prtn_targets->targets[index].range.target_reflectance_pc;
		ptarget->targets[t_index].target_status =
			prtn_targets->targets[index].range.target_status;

		status = vl53lb_pop_results_3sigma(
			(int32_t)ptarget->targets[t_index].median_sigma_mm,
			ptarget->targets[t_index].median_range_mm,
			palgo);
		if (status < VL53LB_POPULATE_RESULTS_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"Failed to calculate sigma tgt[%u]\n", t_index);
			return status;
		}

		if ((ptarget->targets[t_index].median_range_mm < 0) &&
				(VL53LB_POPULATE_RESULTS_CLIP_NEGATIVE)) {
			ptarget->targets[t_index].median_range_mm =
					VL53LB_POPULATE_RESULTS_CLIP_RNG_MM;
			palgo->median_range_mm_min =
					VL53LB_POPULATE_RESULTS_CLIP_RNG_MM;
			if (palgo->median_range_mm_max < 0) {
				palgo->median_range_mm_max =
					VL53LB_POPULATE_RESULTS_CLIP_RNG_MM;
				VL53LB_HAP_LOGD(
					"Clip tgt %u max range to %u mm\n",
					t_index,
					VL53LB_POPULATE_RESULTS_CLIP_RNG_MM);
			}

			if (ptarget->targets[t_index].target_status ==
					VL53LB_TARGET_STATUS__VALID) {
				ptarget->targets[t_index].target_status =
					VL53LB_TARGET_STATUS__VALID_CLIPPED;
				VL53LB_HAP_LOGD(
					"Clip tgt %u range to %u mm\n",
					t_index,
					VL53LB_POPULATE_RESULTS_CLIP_RNG_MM);
			}
			VL53LB_HAP_LOGD(
				"Clip tgt %u range to %u mm\n",
				t_index,
				VL53LB_POPULATE_RESULTS_CLIP_RNG_MM);
		}

		ptarget->targets[t_index].median_range_mm_min =
				(int32_t)palgo->median_range_mm_min;
		ptarget->targets[t_index].median_range_mm_max =
				(int32_t)palgo->median_range_mm_max;

		if (target_status == VL53LB_TARGET_STATUS__VALID_HIGH_REFLECTANCE) {
			high_reflectance_flag = 1U;
		}
		filled_target_count++;
		t_index++;
	}
	ptarget->no_of_targets = filled_target_count;
	return status;
}

static uint32_t vl53lb_pop_results_target_status_filter(
	uint32_t *status_array,
	uint32_t target_status)
{
	uint32_t filter_target = 1U;
	uint32_t i = 0U;

	for (i = 0U; i < VL53LB_TARGET_NB_STATUS; i++) {
		if (status_array[i] == VL53LB_POPULATE_RESULTS_255) {

			VL53LB_HAP_LOGD(
				"End of status array reached at index %u\n", i);
			break;
		}
		if (target_status == status_array[i]) {
			filter_target = 0U;
			break;
		}
	}
	return filter_target;
}
