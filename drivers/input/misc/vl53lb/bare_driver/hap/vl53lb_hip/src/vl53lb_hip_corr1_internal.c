/*******************************************************************************
* @file    vl53lb_hip_corr1_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_corr1_luts.h"
#include "vl53lb_hip_corr1_errors.h"
#include "vl53lb_hip_corr1_maths.h"
#include "vl53lb_hip_corr1_shapes.h"
#include "vl53lb_hip_corr1_internal.h"

void vl53lb_hip_corr1_init_default(
	uint8_t                            hist_type,
	struct  vl53lb_hap_hist_pipe_cfg  *pcfg,
	struct  vl53lb_hip_corr1_algo     *palgo)
{

	palgo->ip.corr_ctrl_xtalk_en = 0U;
	if (hist_type == VL53LB_HIST_TYPE__RTN_ARRAY) {
		palgo->ip.corr_ctrl_xtalk_en = pcfg->xtalk_corr_mode.mode_en;
		VL53LB_HAP_LOGD(
			"XTalk corr %u\n",
			palgo->ip.corr_ctrl_xtalk_en);
	}

	palgo->ip.corr_ctrl_closest_en = pcfg->hist_mode.corr_target_select;

	if (hist_type == VL53LB_HIST_TYPE__REF_ARRAY) {
		palgo->ip.corr_window_start = pcfg->hist_start_bin_ref;
		palgo->ip.corr_window_end   = pcfg->hist_end_bin_ref;
	} else {
		palgo->ip.corr_window_start = pcfg->hist_start_bin_rtn;
		palgo->ip.corr_window_end   = pcfg->hist_end_bin_rtn;
	}
}

void vl53lb_hip_corr1_init_xtalk_edge(
	struct  vl53lb_hap_hist_pipe_cfg  *pcfg,
	struct  vl53lb_hip_corr1_algo     *palgo)
{
	palgo->ip.corr_ctrl_xtalk_en = 0U;
	palgo->ip.corr_window_start  = pcfg->xtalk_adaptive_start_bin;
	palgo->ip.corr_window_end    = pcfg->xtalk_adaptive_end_bin;
}

void vl53lb_hip_corr1_init_coeffs(
	struct  vl53lb_hap_hist_pipe_cfg  *pcfg,
	struct  vl53lb_hip_corr1_algo     *palgo)
{

	uint32_t i     = 0U;
	uint32_t coeff = 0U;

	struct vl53lb_hip_corr1_filter *pfilter = &(palgo->filter);

	for (i = 0U; i < VL53LB_DEF__CORR_FILTER_COEFFS_SIZE; i++) {
		coeff = (uint32_t)pcfg->corr_filter_coeffs_data[i];
		coeff = (coeff + 32U) >> 6U;

		if (coeff > VL53LB_DEF__HIP_CORR1_FILTER_COEFF_MAX) {
			coeff = VL53LB_DEF__HIP_CORR1_FILTER_COEFF_MAX;
			VL53LB_HAP_LOGD(
				"Filter coeff %u clipped to max %u\n",
				i,
				VL53LB_DEF__HIP_CORR1_FILTER_COEFF_MAX);
		}

		pfilter->coeffs_data[i] = (uint8_t)coeff;
	}

	if (pcfg->corr_filter_coeffs_size < 1U) {
		pfilter->coeffs_size = 1;
		pfilter->latency     = 0;
	} else if (pcfg->corr_filter_coeffs_size >= (uint8_t)VL53LB_DEF__CORR_FILTER_COEFFS_SIZE) {
		pfilter->coeffs_size = (int32_t)VL53LB_DEF__CORR_FILTER_COEFFS_SIZE;
		pfilter->latency     = (int32_t)(VL53LB_DEF__CORR_FILTER_COEFFS_SIZE >> 1U);
	} else {
		pfilter->coeffs_size = (int32_t)pcfg->corr_filter_coeffs_size;
		pfilter->latency     = (int32_t)(pcfg->corr_filter_coeffs_size >> 1U);
	}
}

int32_t vl53lb_hip_corr1_shape_init(
	uint32_t                         distance_mode,
	uint32_t                         force_rectangular_pulse,
	int32_t                          filter_latency,
	struct  vl53lb_hip_corr1_hist   *pshape)
{

	int32_t  status = VL53LB_HIP_CORR1_NO_ERROR;

	if (force_rectangular_pulse > 0U) {
		vl53lb_hip_corr1_shape_rectangular(
			filter_latency,
			pshape);
		return status;
	}

	switch (distance_mode) {

	case VL53LB_DISTANCE_MODE__SHORT:
		vl53lb_hip_corr1_shape_short(
			filter_latency,
			pshape);
		break;

	case VL53LB_DISTANCE_MODE__MEDIUM:
		vl53lb_hip_corr1_shape_medium(
			filter_latency,
			pshape);
		break;

	case VL53LB_DISTANCE_MODE__LONG:
		vl53lb_hip_corr1_shape_long(
			filter_latency,
			pshape);
		break;

	case VL53LB_DISTANCE_MODE__EXTENDED:
		vl53lb_hip_corr1_shape_extended(
			filter_latency,
			pshape);
		break;

	default:
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__SHAPE_INIT,
			(uint8_t)VL53LB_HAP_INVALID_DISTANCE_MODE,
			(uint8_t)1);
		break;
	}

	return status;
}

void vl53lb_hip_corr1_clear_xmon_edge(
	struct  vl53lb_hap_xmon_edge_data  *pedge)
{
	pedge->edge_location = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pedge->edge_status = 0;
	pedge->edge_snr = 0U;
}

void vl53lb_hip_corr1_clear_rng_xtalk_data(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal,
	struct  vl53lb_hap_rng_xtalk_data            *pdata)
{

	pdata->xtalk_monitor_mcps_per_spad        = 0U;
	pdata->xtalk_monitor_mcps_per_spad_sigma  = 0U;
	pdata->xtalk_monitor_mcps_per_spad_scaled = 0U;
	pdata->xtalk_monitor_location       = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pdata->xtalk_monitor_status         = 0;
	pdata->xtalk_monitor_change_flag    = 0U;

	pdata->xtalk_adaptive_use_default   = 1U;
	pdata->xtalk_applied_mcps_per_spad  = 0U;
	pdata->xtalk_rate_fractional_bits   = (uint32_t)pcal->mcps_frac_bits;
}

void vl53lb_hip_corr1_clear_target(
	struct  vl53lb_hap_rng_target_data *ptgt)
{

	memset(ptgt, 0U, sizeof(struct vl53lb_hap_rng_target_data));

	ptgt->corr.peak_location =
		(int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	ptgt->range.median_bin =
		(int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;

}

void vl53lb_hip_corr1_clear_work_peak(
	struct  vl53lb_hip_corr1_work     *pwork)
{

	struct  vl53lb_hip_corr1_hist  *phist = &(pwork->hist);
	struct  vl53lb_hap_corr_data   *pcorr = &(pwork->corr);

	memset(phist, 0U, sizeof(struct vl53lb_hip_corr1_hist));
	memset(pcorr, 0U, sizeof(struct vl53lb_hap_corr_data));
}

void vl53lb_hip_corr1_clear_results(
	struct  vl53lb_hap_device_results   *presults)
{

	uint32_t  i = 0U;
	struct  vl53lb_hap_rng_targets_data *ptgts = &(presults->rtn_targets);
	struct  vl53lb_hap_rng_target_data  *ptgt  = NULL;

	ptgts->max_targets = VL53LB_DEF__MAX_TARGETS_PER_ZONE;
	ptgts->no_of_targets = 0U;

	for (i = 0U ; i < VL53LB_DEF__MAX_TARGETS_PER_ZONE; i++) {
		ptgt = &(ptgts->targets[i]);
		vl53lb_hip_corr1_clear_target(ptgt);
	}
}

void vl53lb_hip_corr1_copy_target(
	struct  vl53lb_hap_rng_target_data *psrc,
	struct  vl53lb_hap_rng_target_data *pdest)
{
	memcpy(
		pdest,

		psrc,

		sizeof(struct vl53lb_hap_rng_target_data));
}

void vl53lb_hip_corr1_clear(
	struct  vl53lb_hap_device_results  *presults,
	struct  vl53lb_hip_corr1_work      *pwork)
{

	vl53lb_hip_corr1_clear_work_peak(pwork);
	vl53lb_hip_corr1_clear_results(presults);
}

void vl53lb_hip_corr1_padded_hist(
	struct  vl53lb_hap_hist_data     *pip,
	struct  vl53lb_hip_corr1_filter  *pfilter,
	struct  vl53lb_hip_corr1_hist    *pop)
{

	int32_t i = 0;
	int32_t b = 0;

	int32_t   no_of_bins = (int32_t)pip->channel.hist__no_of_bins;
	int32_t   start_bin  = pfilter->latency;
	int32_t   end_bin    = 0;
	uint32_t  amb_events_per_bin = pip->amb.amb_events_per_bin_int;

	no_of_bins  =
		(no_of_bins > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) ?
		(int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS :
		no_of_bins;
	end_bin = start_bin + no_of_bins - 1;

	pop->no_of_bins = no_of_bins;
	pop->amb_events_per_bin = amb_events_per_bin;

	for (b = 0; b < (int32_t)VL53LB_DEF__HIP_CORR1_MAX_BINS; b++) {
		pop->data[b] = amb_events_per_bin;
		if ((b >= start_bin) && (b <= end_bin)) {
			i = b - start_bin;
			if ((i >= 0) && (i < no_of_bins)) {
				pop->data[b] = pip->events.hist__bin_events[i];
			}
		}
	}
}

void vl53lb_hip_corr1_filter_init(
	struct  vl53lb_hip_corr1_algo  *palgo,
	struct  vl53lb_hip_corr1_work  *pwork)
{
	int32_t  i = 0U;
	uint32_t tmp32u0  = 0U;
	uint32_t corr_sum = 0U;

	struct  vl53lb_hip_corr1_filter  *pfilter = &(palgo->filter);
	struct  vl53lb_hip_corr1_hist    *phist   = &(pwork->hist);

	for (i = 0;
		((i < pfilter->coeffs_size) && (i < (int32_t)VL53LB_DEF__CORR_FILTER_COEFFS_SIZE));
		i++) {
		tmp32u0 = phist->amb_events_per_bin * pfilter->coeffs_data[i];
		corr_sum += tmp32u0;
	}

	palgo->min.corr_init = corr_sum >> 4U;
}

void vl53lb_hip_corr1_filter(
	int32_t                           bs,
	int32_t                           be,
	uint32_t                          corr_amb,
	struct  vl53lb_hip_corr1_hist    *phist,
	struct  vl53lb_hip_corr1_filter  *pfilter,
	struct  vl53lb_hap_corr_data     *pcorr)
{

	int32_t   b  = 0;
	int32_t   i  = 0;
	int32_t   f  = 0;
	int32_t   ws = 0;
	int32_t   we = 0;
	int32_t   max_hist_bins = (int32_t)VL53LB_DEF__HIP_CORR1_MAX_BINS;
	int32_t   max_corr_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;
	uint32_t  tmp32u0    = 0U;
	uint32_t  corr_sum   = 0U;
	uint32_t  corr_value = 0U;
	uint32_t  corr_max   = 0U;

	pcorr->no_of_bins    = phist->no_of_bins;
	pcorr->peak_location = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pcorr->peak_corr     = 0U;
	pcorr->amb           = corr_amb;

	ws = (bs < 0) ? 0 : bs;
	we = (be >= max_corr_bins) ? (max_corr_bins - 1) : be;

	for (b = ws; b <= we; b++) {

		corr_sum = 0U;
		for (i = 0; i < pfilter->coeffs_size; i++) {
			f = b + i;
			if (f < max_hist_bins) {
				tmp32u0 = phist->data[f] *
						pfilter->coeffs_data[i];
				corr_sum += tmp32u0;
			}
		}
		corr_value = corr_sum >> 4U;

		if (corr_value > corr_max) {
			corr_max = corr_value;
			pcorr->peak_location = b;
			pcorr->peak_corr = corr_max;
		}

		pcorr->data[b] = corr_value;
	}
}

void vl53lb_hip_corr1_filter_min(
	struct  vl53lb_hip_corr1_algo  *palgo,
	struct  vl53lb_hip_corr1_work  *pwork)
{

	int32_t   b  = 0;
	int32_t   bs = (int32_t)(palgo->ip.corr_window_start);
	int32_t   be = (int32_t)(palgo->ip.corr_window_end);

	struct  vl53lb_hip_corr1_filter  *pfilter = &(palgo->filter);
	struct  vl53lb_hap_corr_data     *pcorr   = &(pwork->corr);

	int32_t   latency = pfilter->latency;
	int32_t   ws = bs + latency;
	int32_t   we = be - latency;
	int32_t   max_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;
	uint32_t  corr_min   = VL53LB_DEF__HIP_CORR_OP_DATA_MAX;

	ws = (ws < 0) ? 0 : ws;
	we = (we >= max_bins) ? (max_bins - 1) : we;

	for (b = ws; b <= we; b++) {
		if (pcorr->data[b] < corr_min) {
			corr_min = pcorr->data[b];
			VL53LB_HAP_LOGD(
				"New min %u at %d",
				corr_min, b);
		}
	}

	palgo->min.corr_min  = corr_min;
}

void vl53lb_hip_corr1_calc_xtalk(
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork,
	struct  vl53lb_hap_target_corr_data  *ptgt_corr)
{

	int32_t   i  = 0;
	int32_t   f  = 0;
	int32_t   peak_location = ptgt_corr->peak_location;
	int32_t   coeffs_size = 0;
	uint32_t  tmp32u0  = 0U;
	uint32_t  corr_sum = 0U;

	struct  vl53lb_hip_corr1_filter  *pfilter = &(palgo->filter);
	struct  vl53lb_hip_corr1_hist    *pxtalk  = &(pwork->hist);

	coeffs_size =
		(pfilter->coeffs_size <= (int32_t)VL53LB_DEF__CORR_FILTER_COEFFS_SIZE) ?
		pfilter->coeffs_size :
		(int32_t)VL53LB_DEF__CORR_FILTER_COEFFS_SIZE;

	ptgt_corr->xtalk_corr = 0U;

	if ((palgo->ip.corr_ctrl_xtalk_en > 0U) &&
	    (peak_location >= 0) &&
		(peak_location < (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS)) {

		corr_sum = 0U;
		for (i = 0; i < coeffs_size; i++) {
			f = peak_location + i;
			if (f < (int32_t)VL53LB_DEF__HIP_CORR1_MAX_BINS) {
				tmp32u0 = pxtalk->data[f] * pfilter->coeffs_data[i];
				corr_sum += tmp32u0;
			}
		}
		ptgt_corr->xtalk_corr = corr_sum >> 4U;
	}
}

uint32_t vl53lb_hip_corr1_bin_valid(
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hap_target_corr_data  *ptgt_corr)
{

	uint32_t is_valid = 0U;

	ptgt_corr->peak_sigma =
		vl53lb_hip_corr1_calc_bin_sigma(
			ptgt_corr->peak_corr,
			ptgt_corr->xtalk_corr,
			pcfg->corr_snr_wrap_safety_events);

	ptgt_corr->peak_snr =
		vl53lb_hip_corr1_calc_bin_snr(
			ptgt_corr->peak_corr,
			palgo->ip.corr_amb,
			ptgt_corr->peak_sigma);

	is_valid = (ptgt_corr->peak_snr >= pcfg->corr_snr_thresh) ? 1U : 0U;

	return is_valid;
}

void vl53lb_hip_corr1_find_peak(
	struct  vl53lb_hap_hist_pipe_cfg   *pcfg,
	struct  vl53lb_hip_corr1_algo      *palgo,
	struct  vl53lb_hip_corr1_work      *pwork,
	struct  vl53lb_hap_rng_target_data *ptgt)
{

	int32_t   b  = 0;
	int32_t   bs = (int32_t)(palgo->ip.corr_window_start);
	int32_t   be = (int32_t)(palgo->ip.corr_window_end);

	struct  vl53lb_hap_corr_data         *pcorr   = &(pwork->corr);
	struct  vl53lb_hap_target_corr_data  *ppeak   = &(ptgt->corr);

	int32_t   max_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;
	uint32_t  corr_max = 0U;

	ppeak->xtalk_corr    = 0U;
	ppeak->peak_location = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	ppeak->peak_corr     = 0U;
	ppeak->peak_sigma    = 0U;
	ppeak->peak_snr      = 0U;
	ppeak->peak_status   = 0U;

	bs = (bs < 0) ? 0 : bs;
	be = (be >= max_bins) ? (max_bins - 1) : be;

	for (b = bs; b <= be; b++) {
		if (pcorr->data[b] > corr_max) {
			corr_max = pcorr->data[b];
			ppeak->peak_location = b;
			ppeak->peak_corr = corr_max;
		}
	}

	if (ppeak->peak_location >= (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) {
		VL53LB_HAP_LOGI(
			"No Peak found in range: %d to %d\n", bs, be);
		return;
	}

	vl53lb_hip_corr1_calc_xtalk(
		palgo,
		pwork,
		&(ptgt->corr));

	ppeak->peak_status =
		vl53lb_hip_corr1_bin_valid(
			pcfg,
			palgo,
			&(ptgt->corr));
}

uint32_t vl53lb_hip_corr1_shape_scale_factor(
	struct  vl53lb_hip_corr1_cfg         *pcfg,
	struct  vl53lb_hap_corr_data         *pshape,
	struct  vl53lb_hap_target_corr_data  *ppeak)
{

	uint32_t peak_margin = 0U;
	uint64_t tmp64u0 = 0U;

	peak_margin =
		VL53LB_MUL_32X32_32(
			pcfg->corr_peak_sigma_coeff,
			ppeak->peak_sigma,
			4U);

	tmp64u0 = (uint64_t)ppeak->peak_corr;
	tmp64u0 += (uint64_t)peak_margin;
	tmp64u0 <<= (uint64_t)16U;

	tmp64u0 =
		VL53LB_DIV_64D64_64(
			tmp64u0,
			(uint64_t)pshape->peak_corr);

	return (uint32_t)tmp64u0;
}

void vl53lb_hip_corr1_save_target_strongest_first_order(
	struct   vl53lb_hap_rng_target_data   *pnew_tgt,
	struct   vl53lb_hap_rng_targets_data  *ptgts)
{

	uint32_t i = 0U;

	i = ptgts->no_of_targets;

	if (i < VL53LB_DEF__MAX_TARGETS_PER_ZONE) {

		ptgts->no_of_targets++;

		memcpy(
			&(ptgts->targets[i]),

			pnew_tgt,

			sizeof(struct vl53lb_hap_rng_target_data));
	}
}

void vl53lb_hip_corr1_save_target_closest_first_order(
	struct   vl53lb_hap_rng_target_data   *pnew_tgt,
	struct   vl53lb_hap_rng_targets_data  *ptgts)
{

	uint32_t no_of_targets = ptgts->no_of_targets;
	uint32_t max_targets   = VL53LB_DEF__MAX_TARGETS_PER_ZONE;
	uint32_t i             = no_of_targets;
	uint32_t median_phase  = pnew_tgt->range.median_phase;

	if (ptgts->no_of_targets == 0U) {

		vl53lb_hip_corr1_copy_target(
			pnew_tgt,
			&(ptgts->targets[0]));
		ptgts->no_of_targets = 1U;
		return;
	}

	while ((i > 0) &&
		(median_phase < ptgts->targets[i - 1].range.median_phase)) {

		if (i < max_targets) {
			vl53lb_hip_corr1_copy_target(
				&(ptgts->targets[i - 1]),
				&(ptgts->targets[i]));
			VL53LB_HAP_LOGD(
				"Shift Target: Copy from index %d to index %d\n",
				 i - 1, i);
		}

		i--;
	}

	if (i < max_targets) {
		vl53lb_hip_corr1_copy_target(
			pnew_tgt,
			&(ptgts->targets[i]));
		VL53LB_HAP_LOGD(
			"Copying target to index: %d\n",
			i);
	}

	if (ptgts->no_of_targets < max_targets) {
		ptgts->no_of_targets++;
		VL53LB_HAP_LOGD(
			"Incrementing no of targets %d\n",
			ptgts->no_of_targets);
	}

}

int32_t vl53lb_hip_corr1_interp_location(
	int32_t                          ip_peak_location,
	int32_t                          op_bin_idx,
	struct  vl53lb_hip_corr1_cfg    *pcfg,
	struct  vl53lb_hip_corr1_widen  *pdata)
{

	int32_t  phase = 0;
	int32_t  widen = 0;

	phase = ip_peak_location;
	phase *= (int32_t)VL53LB_DEF__HIP_PHASE__UNITY;
	pdata->ip_peak_phase = phase;

	phase = op_bin_idx;
	phase *= (int32_t)VL53LB_DEF__HIP_PHASE__UNITY;
	pdata->op_bin_phase = phase;

	phase = pcfg->corr_shape_peak_location;
	phase *= (int32_t)VL53LB_DEF__HIP_PHASE__UNITY;
	pdata->op_peak_phase = phase;

	widen = (int32_t)(pcfg->corr_shape_widen_left << 4U);
	if (pdata->op_bin_phase < pdata->op_peak_phase) {
		pdata->op_bin_phase += widen;
		if (pdata->op_bin_phase > pdata->op_peak_phase) {
			pdata->op_bin_phase = pdata->op_peak_phase;
			VL53LB_HAP_LOGD(
				"Left Widen: Clipping peak phase\n");
		}
	}

	widen = (int32_t)(pcfg->corr_shape_widen_right << 4U);

	if (pdata->op_bin_phase > pdata->op_peak_phase) {
		pdata->op_bin_phase -= widen;
		if (pdata->op_bin_phase < pdata->op_peak_phase) {
			pdata->op_bin_phase = pdata->op_peak_phase;
			VL53LB_HAP_LOGD(
				"Right Widen: Clipping peak phase\n");
		}
	}

	pdata->phase_offset =
		pdata->ip_peak_phase - pdata->op_peak_phase;

	pdata->interp_bin_phase =
		pdata->op_bin_phase + pdata->phase_offset;

	if (pdata->interp_bin_phase < 0) {
		pdata->interp_bin_idx = pdata->interp_bin_phase;
		pdata->interp_bin_idx -=
				((int32_t)VL53LB_DEF__HIP_PHASE__UNITY - 1);
		pdata->interp_bin_idx /= (int32_t)VL53LB_DEF__HIP_PHASE__UNITY;
	} else {
		pdata->interp_bin_idx = pdata->interp_bin_phase;
		pdata->interp_bin_idx /= (int32_t)VL53LB_DEF__HIP_PHASE__UNITY;
	}

	pdata->interp_frac_phase  = pdata->interp_bin_phase;
	pdata->interp_frac_phase -=
		(pdata->interp_bin_idx * (int32_t)VL53LB_DEF__HIP_PHASE__UNITY);

	return pdata->interp_bin_idx;
}

void vl53lb_hip_corr1_widen_and_shift(
	struct  vl53lb_hap_corr_data        *pip_shape,
	struct  vl53lb_hip_corr1_cfg        *pcfg,
	struct  vl53lb_hip_corr1_widen      *pdata,
	struct  vl53lb_hap_corr_data        *pop_shape)
{

	uint32_t  corr_shape_bin_data = 0U;
	int32_t  b = 0;
	int32_t  i = 0;

	memset(
		pop_shape,
		0U,
		sizeof(struct  vl53lb_hap_corr_data));

	pop_shape->no_of_bins = pip_shape->no_of_bins;
	if (pop_shape->no_of_bins > (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) {
		pop_shape->no_of_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;
		VL53LB_HAP_LOGD(
			"Clipping number of bins to max: %d\n",
			pop_shape->no_of_bins);
	}

	pop_shape->peak_location = (int32_t)pcfg->corr_shape_peak_location;

	for (b = 0; (b < pop_shape->no_of_bins); b++) {

		i =
			vl53lb_hip_corr1_interp_location(
				pip_shape->peak_location,
				b,
				pcfg,
				pdata);

		if ((i < 0) || (i >= pop_shape->no_of_bins)) {

			corr_shape_bin_data = 0U;
			VL53LB_HAP_LOGD(
				"Interp location beyond range: %d\n",
				b);

		} else if (i == (pop_shape->no_of_bins - 1)) {

			corr_shape_bin_data = pip_shape->data[i];
			VL53LB_HAP_LOGD(
				"Interp location at last bin: %d\n",
				b);

		} else {

			corr_shape_bin_data =
				vl53lb_hip_corr1_shape_linear_interp(
					pdata->interp_frac_phase,
					(int32_t)pip_shape->data[i],
					(int32_t)pip_shape->data[i + 1],
					(int32_t)VL53LB_DEF__HIP_CORR_OP_DATA_MAX);

		}

		if (corr_shape_bin_data > pop_shape->peak_corr) {
			pop_shape->peak_corr = corr_shape_bin_data;
			VL53LB_HAP_LOGD("New peak corr at bin: %d\n", b);
		}

		pop_shape->data[b] = corr_shape_bin_data;
	}
}
