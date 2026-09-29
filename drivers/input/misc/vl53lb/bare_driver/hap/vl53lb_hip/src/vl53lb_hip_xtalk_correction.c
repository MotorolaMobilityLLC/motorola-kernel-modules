/*******************************************************************************
* @file    vl53lb_hip_xtalk_correction.c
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
#include "vl53lb_hip_xtalk_corr_errors.h"
#include "vl53lb_hip_xtalk_corr_version.h"
#include "vl53lb_hip_xtalk_correction.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_hip_xtalk_correction_get_version(
		struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HIP_XTALK_CORR_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_CORRECTION_ID,
			VL53LB_HIP_XTALK_CORR_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_HIP_XTALK_CORR_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_XTALK_CORR_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_XTALK_CORR_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_XTALK_CORR_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_xtalk_correction_main(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist_ip,
	struct  vl53lb_hap_hist_data      *pxtalk,
	struct  vl53lb_hap_hist_data      *phist_op)
{

	int32_t status = VL53LB_HIP_XTALK_CORR_NO_ERROR;

	uint32_t b          = 0U;
	uint32_t no_of_bins = 0U;
	uint32_t hist_no_of_bins  = 0U;
	uint32_t hist_type        = 0U;
	uint32_t hist_bin_events  = 0U;
	uint32_t xtalk_bin_events = 0U;
	uint32_t corr_bin_events  = 0U;

	struct  vl53lb_hap_hist_pipe_cfg  *pcfg = NULL;
	struct  vl53lb_hap_hist_data  *phist_corr = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_CORRECTION_ID,
			VL53LB_HIP_XTALK_CORR_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (phist_ip == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_CORRECTION_ID,
			VL53LB_HIP_XTALK_CORR_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pxtalk == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_CORRECTION_ID,
			VL53LB_HIP_XTALK_CORR_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	pcfg = &(pdevice->cfg.hist_pipe_cfg);

	hist_type = phist_ip->channel.hist__type;
	phist_corr = phist_ip;

	if (phist_op != NULL) {
		memcpy(
			phist_op,

			phist_ip,

			sizeof(struct vl53lb_hap_hist_data));
		phist_corr = phist_op;
	}

	if ((pcfg->xtalk_corr_mode.mode_en > 0U) &&
		(hist_type == VL53LB_HIST_TYPE__RTN_ARRAY)) {

		hist_no_of_bins = phist_ip->channel.hist__no_of_bins;
		no_of_bins = pxtalk->channel.hist__no_of_bins;

		if (no_of_bins > VL53LB_DEF__HIP_HIST_MAX_BINS) {
			no_of_bins = VL53LB_DEF__HIP_HIST_MAX_BINS;
			VL53LB_HAP_LOGD(
				"no_of_bins truncated to %d\n",
				VL53LB_DEF__HIP_HIST_MAX_BINS);
		}

		if (no_of_bins > hist_no_of_bins) {
			no_of_bins = hist_no_of_bins;
			VL53LB_HAP_LOGD(
				"no_of_bins truncated to hist_no_of_bins %d\n",
				hist_no_of_bins);
		}

		for (b = 0U; b < no_of_bins; b++) {

			hist_bin_events = phist_ip->events.hist__bin_events[b];
			xtalk_bin_events = pxtalk->events.hist__bin_events[b];

			corr_bin_events = 0U;
			if (hist_bin_events > xtalk_bin_events) {
				corr_bin_events = hist_bin_events;
				corr_bin_events -= xtalk_bin_events;
			}

			phist_corr->events.hist__bin_events[b] = corr_bin_events;
		}
	}

	return status;
}
