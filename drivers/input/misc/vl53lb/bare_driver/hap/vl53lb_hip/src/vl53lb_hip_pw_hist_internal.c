/*******************************************************************************
* @file    vl53lb_hip_pw_hist_internal.c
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
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_pw_hist_defs.h"
#include "vl53lb_hip_pw_hist_maths.h"
#include "vl53lb_hip_pw_hist_internal.h"
#include "vl53lb_hap_platform_log.h"

void vl53lb_hip_pw_hist_init_input(
	struct  vl53lb_hap_hist_pipe_cfg    *pcfg,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_hist_data        *pxtalk,
	struct  vl53lb_hip_pw_hist_algo     *palgo)
{

	if ((phist->channel.hist__type == VL53LB_HIST_TYPE__RTN_ARRAY) &&
		(pxtalk != NULL)) {
		palgo->ip.pw_hist_ctrl_xtalk_en = pcfg->xtalk_corr_mode.mode_en;
		VL53LB_HAP_LOGD("RTN_ARRAY, xtalk correction enabled");
	} else {
		palgo->ip.pw_hist_ctrl_xtalk_en = 0U;
		VL53LB_HAP_LOGD("not RTN_ARRAY, disabling xtalk correction");
	}

	palgo->ip.pw_hist_latency = (int32_t)pcfg->pw_hist_filter_half_width;
}

int32_t vl53lb_hip_pw_hist_window_bin_idx(
	int32_t peak_location,
	int8_t  offset)
{
	int32_t bin_idx = peak_location + (int32_t)offset;

	if (bin_idx < 0) {
		bin_idx = 0;
		VL53LB_HAP_LOGD(
			"bin_idx < 0, setting to 0");
	}

	if (bin_idx > VL53LB_DEF__HIP_PW_HIST_MAX_WINDOW_IDX) {
		bin_idx = VL53LB_DEF__HIP_PW_HIST_MAX_WINDOW_IDX;
		VL53LB_HAP_LOGD(
			"bin_idx > %d, setting to %d",
			VL53LB_DEF__HIP_PW_HIST_MAX_WINDOW_IDX,
			VL53LB_DEF__HIP_PW_HIST_MAX_WINDOW_IDX);
	}

	return bin_idx;
}

int32_t vl53lb_hip_pw_hist_search_bin_idx(
	int32_t peak_location,
	int8_t  offset)
{
	int32_t bin_idx = peak_location + (int32_t)offset;

	if (bin_idx < 0) {
		bin_idx = 0;
		VL53LB_HAP_LOGD(
			"bin_idx < 0, setting to 0");
	}

	if (bin_idx > VL53LB_DEF__HIP_PW_HIST_MAX_SEARCH_IDX) {
		bin_idx = VL53LB_DEF__HIP_PW_HIST_MAX_SEARCH_IDX;
		VL53LB_HAP_LOGD(
			"bin_idx > %d, setting to %d",
			VL53LB_DEF__HIP_PW_HIST_MAX_SEARCH_IDX,
			VL53LB_DEF__HIP_PW_HIST_MAX_SEARCH_IDX);
	}

	return bin_idx;
}

void vl53lb_hip_pw_hist_init_window(
	struct  vl53lb_hap_hist_pipe_cfg    *pcfg,
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo)
{

	palgo->window.window_start =
		vl53lb_hip_pw_hist_window_bin_idx(
			ptgt->corr.peak_location,
			pcfg->pw_hist_window_start.offset);

	palgo->window.window_end =
		vl53lb_hip_pw_hist_window_bin_idx(
			ptgt->corr.peak_location,
			pcfg->pw_hist_window_end.offset);

	palgo->window.search_start =
		vl53lb_hip_pw_hist_search_bin_idx(
			ptgt->corr.peak_location,
			pcfg->pw_hist_search_start.offset);

	palgo->window.search_end =
		vl53lb_hip_pw_hist_search_bin_idx(
			ptgt->corr.peak_location,
			pcfg->pw_hist_search_end.offset);
}

void vl53lb_hip_pw_hist_clear(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_work     *pwork)
{

	memset(pwork, 0U, sizeof(struct vl53lb_hip_pw_hist_work));

	ptgt->range.median_bin   = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	ptgt->range.median_phase = VL53LB_DEF__HIP_PHASE__MAX;
	ptgt->range.median_range_snr = 0U;

	ptgt->events.amb_events    = 0U;
	ptgt->events.rng_events    = 0U;
	ptgt->events.sig_events    = 0U;
	ptgt->events.xtalk_events  = 0U;
}

void vl53lb_hip_pw_hist_filter(
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork)
{

	int32_t ws = palgo->window.window_start;
	int32_t we = palgo->window.window_end;
	int32_t b = 0;
	int32_t i = 0;
	int32_t f = 0;
	int32_t no_of_bins = (int32_t)phist->channel.hist__no_of_bins;
	int32_t filter_sum = 0;

	uint32_t  amb_events_per_bin = phist->amb.amb_events_per_bin_int;
	uint32_t  bin_events = 0U;

	struct vl53lb_hip_pw_hist_data *pdata = &(pwork->data);

	int32_t pw_hist_latency = palgo->ip.pw_hist_latency;

	no_of_bins  =
		(no_of_bins > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) ?
		(int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS :
		no_of_bins;

	for (b = ws; b <= we; b++) {

		filter_sum = 0U;

		for (i = -pw_hist_latency; i < pw_hist_latency; i++) {

			f = b + i;

			if ((f < 0) || (f >= no_of_bins)) {
				bin_events = amb_events_per_bin;
				VL53LB_HAP_LOGD("using amb_events_per_bin");
			} else if ((f < ws) || (f > we)) {
				bin_events = amb_events_per_bin;
				VL53LB_HAP_LOGD("bin outside window");
			} else {
				bin_events = phist->events.hist__bin_events[f];
				VL53LB_HAP_LOGD("bin_events[%d] = %u",
						f, bin_events);
			}

			if (i < 0) {
				filter_sum += (int32_t)bin_events;
				VL53LB_HAP_LOGD(
					"adding bin_events to filter_sum");
			} else {
				filter_sum -= (int32_t)bin_events;
				VL53LB_HAP_LOGD(
					"subtract bin_events from filter_sum");
			}
		}

		pdata->pw_hist_filtered[b] = filter_sum;
	}
}

void vl53lb_hip_pw_hist_search(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork)
{

	int32_t ws = palgo->window.search_start;
	int32_t we = palgo->window.search_end;
	int32_t b = 0;

	struct vl53lb_hap_target_range_data  *prng  = &(ptgt->range);
	struct vl53lb_hip_pw_hist_data       *pdata = &(pwork->data);

	prng->median_bin   = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	prng->median_phase = VL53LB_DEF__HIP_PHASE__MAX;
	prng->median_range_snr = 0U;

	for (b = ws; b <= we; b++) {

		if ((pdata->pw_hist_filtered[b] <= 0) &&
				(pdata->pw_hist_filtered[b + 1] > 0)) {
			prng->median_bin = (uint8_t)b;
			prng->median_range_snr = (uint32_t)ptgt->corr.peak_snr;

			prng->median_phase =
				vl53lb_hip_pw_hist_calc_median_phase(
					pdata->pw_hist_filtered[b],
					pdata->pw_hist_filtered[b + 1],
					(uint32_t)b);
		}
	}
}

void vl53lb_hip_pw_hist_events(
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_hist_data        *pxtalk,
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork)
{

	int32_t ws = palgo->window.window_start;
	int32_t we = palgo->window.window_end;
	int32_t i = 0;
	int32_t hist_no_of_bins = phist->channel.hist__no_of_bins;
	int32_t xtalk_no_of_bins = (pxtalk != NULL) ? pxtalk->channel.hist__no_of_bins : 0;

	struct vl53lb_hap_target_events_data  *pevents = &(ptgt->events);
	struct vl53lb_hip_pw_hist_data        *pdata   = &(pwork->data);

	hist_no_of_bins  =
		(hist_no_of_bins > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) ?
		(int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS :
		hist_no_of_bins;

	xtalk_no_of_bins  =
		(xtalk_no_of_bins > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) ?
		(int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS :
		xtalk_no_of_bins;

	pdata->pw_hist_amb_events_frac = 0U;

	pevents->amb_events   = 0U;
	pevents->rng_events   = 0U;
	pevents->sig_events   = 0U;
	pevents->xtalk_events = 0U;

	for (i = ws; i <= we; i++) {

		pdata->pw_hist_amb_events_frac +=
			phist->amb.amb_events_per_bin_frac;

		if ((i < 0) || (i >= hist_no_of_bins)) {
			pevents->rng_events +=
				phist->amb.amb_events_per_bin_int;
			VL53LB_HAP_LOGD("using amb_events_per_bin_int");
		} else {
			pevents->rng_events +=
				phist->events.hist__bin_events[i];
			VL53LB_HAP_LOGD("adding hist__bin_events[%d] = %u",
					i, phist->events.hist__bin_events[i]);
		}

		if ((pxtalk != NULL) && (palgo->ip.pw_hist_ctrl_xtalk_en > 0)) {
			if ((i >= 0) && (i < xtalk_no_of_bins)) {
				pevents->xtalk_events +=
					pxtalk->events.hist__bin_events[i];
				VL53LB_HAP_LOGD(
					"adding pxtalk hist__bin_events[%d] = %u",
					i, pxtalk->events.hist__bin_events[i]);
			}
		}
	}

	pevents->amb_events = pdata->pw_hist_amb_events_frac >>
			VL53LB_DEF__HIP_AMB_EVENTS_PER_BIN__FRAC_BITS;

	if (pevents->rng_events > pevents->amb_events) {
		pevents->sig_events = pevents->rng_events - pevents->amb_events;
		VL53LB_HAP_LOGD("sig_events = rng_events - amb_events");
	} else {
		pevents->sig_events = 0U;
		VL53LB_HAP_LOGD("sig_events = 0");
	}
}
