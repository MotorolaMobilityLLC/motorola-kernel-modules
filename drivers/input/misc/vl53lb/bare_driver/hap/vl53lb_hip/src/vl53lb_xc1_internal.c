/*******************************************************************************
* @file    vl53lb_xc1_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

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
#include "vl53lb_xc1_internal.h"
#include "vl53lb_hap_platform_log.h"

void vl53lb_xc1_set_ip_defaults(
	struct  vl53lb_xc1_ip_t  *pip)
{

	pip->cal__distance_mm = 2400;

	pip->cal__reflectance_pc = 1408U;
}

void vl53lb_xc1_set_cfg_defaults(
	struct  vl53lb_xc1_cfg_t  *pcfg)
{

	pcfg->cfg__mode = VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE;

	pcfg->cfg__min_valid_stream_count = 2U;

	pcfg->cfg__tol_median_range_mm = 200;

	pcfg->cfg__min_valid_cal_samples = 32U;

	pcfg->cfg__min_valid_mon_samples = 16U;

	pcfg->cfg__rate_window_end_offset = 3U;

	pcfg->cfg__rate_fractional_bits = 14U;

	pcfg->cfg__rate_scaler = 6144U;

	pcfg->cfg__rate_margin_mcps_per_spad = 0U;

	pcfg->cfg__rate_max_mcps_per_spad = 4096U;

	pcfg->cfg__rate_min_mcps_per_spad = 163U;

	pcfg->cfg__leaky_windows_mm[0] = 1600U;
	pcfg->cfg__leaky_windows_mm[1] = 3200U;

	pcfg->cfg__shape_lut_size = 6U;

	pcfg->cfg__shape_median_bin = 4U;

}

void vl53lb_xc1_clear(
	struct  vl53lb_xc1_algo           *palgo)
{

	palgo->err.algo_id          = VL53LB_XTALK_CAL_GEN1_ID;
	palgo->err.algo_func_id     = VL53LB_XC1_FUNC_ID__FINI;
	palgo->err.algo_error_code  = VL53LB_HAP_NO_ERR;
	palgo->err.algo_error_value = 0U;

	memset(&(palgo->xm_samples),
		0U,
		sizeof(struct vl53lb_xc1_mon_samples_t));
	memset(&(palgo->xm_char), 0U, sizeof(struct vl53lb_xc1_mon_char_t));

	palgo->xm_char.xtalk_mon_fractional_bits =
		palgo->cfg.cfg__rate_fractional_bits;

	memset(&(palgo->window), 0U, sizeof(struct vl53lb_xc1_window_t));
	memset(&(palgo->rng_sums), 0U, sizeof(struct vl53lb_xc1_range_sums_t));
	memset(&(palgo->hist_sums), 0U, sizeof(struct vl53lb_xc1_hist_sums_t));

	memset(&(palgo->rng_avg), 0U, sizeof(struct vl53lb_xc1_range_avg_t));
	memset(&(palgo->hist_avg), 0U, sizeof(struct vl53lb_xc1_hist_avg_t));

	memset(&(palgo->xr_char), 0U, sizeof(struct vl53lb_xc1_rate_char_t));
	memset(&(palgo->xr_cal),
		0U,
		sizeof(struct vl53lb_hap_hist_pipe_cal_xtalk_rate));

	memset(&(palgo->xs_char), 0U, sizeof(struct vl53lb_xc1_shape_char_t));
	memset(&(palgo->xs_cal),
		0U,
		sizeof(struct vl53lb_hap_hist_pipe_cal_xtalk_shape));
	memset(&(palgo->xs_decoded),
		0U,
		sizeof(struct vl53lb_xc1_shape_char_t));

	palgo->xm_status.cal_status         =
		VL53LB_XTALK_CAL_STATUS__INITIALISED;
	palgo->xm_status.rng_status         =
		VL53LB_XTALK_RNG_STATUS__INITIALISED;
	palgo->xm_status.call_count         = 0U;
	palgo->xm_status.valid_sample_count = 0U;
	palgo->xm_status.rng_snr            = 0U;
	palgo->xm_status.rng_mm             = 0;

	palgo->status.cal_status         = VL53LB_XTALK_CAL_STATUS__INITIALISED;
	palgo->status.rng_status         = VL53LB_XTALK_RNG_STATUS__INITIALISED;
	palgo->status.call_count         = 0U;
	palgo->status.valid_sample_count = 0U;
	palgo->status.rng_snr            = 0U;
	palgo->status.rng_mm             = 0;
}

int32_t vl53lb_xc1_check_input(
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_xc1_algo           *palgo)
{
	int32_t  status = VL53LB_XC1_NO_ERROR;

	struct  vl53lb_hap_hist_meta_data    *phist_meta = NULL;
	struct  vl53lb_hap_rng_channel_data  *prtn_chan = NULL;
	struct  vl53lb_xc1_ip_t              *palgo_ip   = NULL;
	struct  vl53lb_xc1_cfg_t             *palgo_cfg  = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_NULL_PTR,
			1U);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_NULL_PTR,
			2U);
		return status;
	}

	phist_meta = &(pdevice->results.hist_meta);

	if (phist_meta->bin_width_mm < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_ERROR_BIN_WIDTH_MM_IS_ZERO,
			3U);
		return status;
	}

	if (phist_meta->bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO,
			4U);
		return status;
	}

	if (phist_meta->amb_events_per_bin_scaler < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_ERROR_AMB_EVENTS_PER_BIN_SCALER_IS_ZERO,
			5U);
		return status;
	}

	prtn_chan = &(pdevice->results.rtn_channel);

	if (prtn_chan->effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_ERROR_RTN_EFFECTIVE_SPADS_IS_ZERO,
			6U);
		return status;
	}

	palgo_cfg = &(palgo->cfg);

	if ((palgo_cfg->cfg__mode == 0U) ||
	    (palgo_cfg->cfg__mode > VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			7U);
		return status;
	}

	palgo_ip = &(palgo->ip);

	if (palgo_ip->cal__distance_mm < 1) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHECK_INPUT,
			VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			8U);
	}

	return status;
}

void vl53lb_xc1_update_monitor_samples(
	uint32_t                            cal_select,
	struct  vl53lb_hap_rng_xtalk_data  *pxmon,
	struct  vl53lb_xc1_mon_samples_t   *pdata)
{

	uint32_t idx = 0U;

	pdata->cal_select = cal_select;
	pdata->xtalk_mon_fractional_bits = pxmon->xtalk_rate_fractional_bits;

	if (pxmon->xtalk_monitor_location !=
				VL53LB_DEF__HIP_INVALID_BIN_LOCATION) {

		idx = pdata->no_of_samples;

		if (idx < VL53LB_DEF__XC1_MAX_SAMPLES) {
			pdata->xtalk_mon_mcps_per_spad[idx] =
				pxmon->xtalk_monitor_mcps_per_spad;
			pdata->xtalk_mon_mcps_per_spad_sigma[idx] =
				pxmon->xtalk_monitor_mcps_per_spad_sigma;
			pdata->no_of_samples++;
		}
	}
}

int32_t vl53lb_xc1_calc_monitor_stats(
	struct  vl53lb_xc1_mon_samples_t *pdata,
	struct  vl53lb_xc1_mon_char_t    *pstats)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	uint8_t  error_code = VL53LB_HAP_NO_ERR;
	uint8_t  error_value = 0U;

	uint32_t no_of_samples = pdata->no_of_samples;

	uint32_t i     = 0U;
	uint32_t rate  = 0U;
	uint32_t rate_min  = 0U;
	uint32_t rate_mean = 0U;
	uint32_t rate_max  = 0U;
	uint32_t delta     = 0U;

	uint64_t rate_sum  = 0U;
	uint64_t rate_var  = 0U;

	uint64_t sigma_sum  = 0U;
	uint32_t sigma_mean = 0U;

	if (no_of_samples < 2U) {

		if (no_of_samples == 0U) {
			error_code  =
				(uint8_t)VL53LB_HAP_ERROR_NO_VALID_SAMPLES;
			error_value = 1U;
		} else {
			error_code  =
				(uint8_t)VL53LB_HAP_ERROR_ONLY_ONE_VALID_SAMPLE;
			error_value = 2U;
		}
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CALC_MONITOR_STATS,
			error_code,
			error_value);
		return status;
	}

	pstats->cal_select    = pdata->cal_select;
	pstats->no_of_samples = no_of_samples;
	pstats->xtalk_mon_fractional_bits = pdata->xtalk_mon_fractional_bits;

	rate_sum = 0U;

	for (i = 0U; i < no_of_samples; i++) {

		rate = pdata->xtalk_mon_mcps_per_spad[i];
		if (i == 0U || rate < rate_min) {
			rate_min = rate;
			VL53LB_HAP_LOGD("New Min %u\n", rate_min);
		}
		if (i == 0U || rate > rate_max) {
			rate_max = rate;
			VL53LB_HAP_LOGD("New Max %u\n", rate_max);
		}
		rate_sum += (uint64_t)rate;
		sigma_sum += (uint64_t)pdata->xtalk_mon_mcps_per_spad_sigma[i];
	}

	rate_mean =
		(uint32_t)VL53LB_DIV_64D64_64(
			rate_sum,
			(uint64_t)no_of_samples);

	pstats->xtalk_mon_mcps_per_spad_max  = rate_max;
	pstats->xtalk_mon_mcps_per_spad_mean = rate_mean;
	pstats->xtalk_mon_mcps_per_spad_min  = rate_min;

	sigma_mean =
		(uint32_t)VL53LB_DIV_64D64_64(
			sigma_sum,
			(uint64_t)no_of_samples);

	pstats->xtalk_mon_mcps_per_spad_sigma_mean = sigma_mean;

	rate_sum = 0U;

	for (i = 0U; i < no_of_samples; i++) {

		rate = pdata->xtalk_mon_mcps_per_spad[i];

		if (rate < rate_mean) {
			delta = rate_mean - rate;
			VL53LB_HAP_LOGD("New Delta %u\n", delta);
		} else {
			delta = rate - rate_mean;
			VL53LB_HAP_LOGD("New Delta %u\n", delta);
		}

		rate_sum += VL53LB_MUL_32X32_64(delta, delta);
	}

	rate_var =
		VL53LB_DIV_64D64_64(
			rate_sum,
			(uint64_t)(no_of_samples - 1U));

	pstats->xtalk_mon_mcps_per_spad_stddev =
		(uint32_t)VL53LB_INTEGER_SQRT_64(rate_var);

	return status;
}

void vl53lb_xc1_calc_timing(
	struct  vl53lb_hap_device_results  *pdevice_res,
	struct  vl53lb_hap_device_cfg      *pdevice_cfg,
	struct  vl53lb_xc1_timing_t        *ptiming)
{

	struct  vl53lb_hap_vcsel_timing   *pcfg  = &(pdevice_cfg->vcsel_timing);
	struct  vl53lb_hap_hist_meta_data *pmeta = &(pdevice_res->hist_meta);

	ptiming->effective_bins_per_pclk = 8U >> pcfg->histo_bin_width;

	ptiming->tactive_pclks   = pcfg->tactive + 1U;
	ptiming->tactive_pclks <<= pcfg->histo_bin_width;
	ptiming->hist_no_of_bins =
		ptiming->tactive_pclks * ptiming->effective_bins_per_pclk;
	ptiming->cal_select      = (uint32_t)pdevice_cfg->timing.cal_select;

	ptiming->bin_width_mm    = (uint32_t)pmeta->bin_width_mm;
	ptiming->bin_duration_us = pmeta->bin_duration_us;
	ptiming->amb_events_per_bin_scaler = pmeta->amb_events_per_bin_scaler;
}

int32_t vl53lb_xc1_is_stream_count_valid(
	struct  vl53lb_hap_rng_meta_data  *prng_meta,
	struct  vl53lb_xc1_cfg_t          *palgo_cfg,
	struct  vl53lb_xc1_status_t       *pstatus)
{

	int32_t  is_valid = 1;
	uint32_t  stream_count = (uint32_t)prng_meta->stream_count;

	pstatus->rng_status = VL53LB_XTALK_RNG_STATUS__VALID;

	if (stream_count < palgo_cfg->cfg__min_valid_stream_count) {
		is_valid = 0;
		pstatus->rng_status =
			VL53LB_XTALK_RNG_STATUS__STREAM_COUNT_SKIP;
		pstatus->rng_snr = 0U;
		pstatus->rng_mm  = 0;
	}

	return is_valid;
}

int32_t vl53lb_xc1_is_range_valid(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_ip_t           *pip,
	struct  vl53lb_xc1_cfg_t          *pcfg,
	struct  vl53lb_xc1_status_t       *pstatus)
{

	int32_t  is_valid  = 1;
	int32_t  delta_mm  = 0;

	struct  vl53lb_hap_rng_targets_data *ptgts =
		&(pdevice->results.rtn_targets);
	struct  vl53lb_hap_target_range_data  *prng = &(ptgts->targets[0].range);

	pstatus->rng_status = VL53LB_XTALK_RNG_STATUS__VALID;
	pstatus->rng_snr = (uint32_t)prng->median_range_snr;
	pstatus->rng_mm  = (int32_t)prng->median_range_mm;

	if ((ptgts->no_of_targets < 1) ||
		(prng->target_status < VL53LB_TARGET_STATUS__VALID)) {
		is_valid = 0;
		pstatus->rng_status =
			VL53LB_XTALK_RNG_STATUS__MEDIAN_RANGE_SNR_FAIL;
	}

	if (prng->median_range_mm < pip->cal__distance_mm) {
		delta_mm = (int32_t)pip->cal__distance_mm -
				(int32_t)prng->median_range_mm;
		VL53LB_HAP_LOGD(
			"Delta -ve %d, Meas %d, Target %d\n",
			delta_mm,
			(int32_t)prng->median_range_mm,
			(int32_t)pip->cal__distance_mm);
	} else {
		delta_mm = (int32_t)prng->median_range_mm -
				(int32_t)pip->cal__distance_mm;
		VL53LB_HAP_LOGD(
			"Delta +ve %d, Meas %d, Target %d\n",
			delta_mm,
			(int32_t)prng->median_range_mm,
			(int32_t)pip->cal__distance_mm);
	}

	if (delta_mm > (int32_t)pcfg->cfg__tol_median_range_mm) {
		is_valid = 0;
		pstatus->rng_status =
			VL53LB_XTALK_RNG_STATUS__MEDIAN_RANGE_TOL_FAIL;
	}

	return is_valid;
}

void vl53lb_xc1_update_range_sums(
	struct  vl53lb_hap_device_results   *pdevice,
	struct  vl53lb_xc1_range_sums_t     *psums)
{

	struct vl53lb_hap_rng_common_data *pcommon   = &(pdevice->rng_common);
	struct vl53lb_hap_rng_meta_data *pmeta     = &(pdevice->rng_meta);
	struct vl53lb_hap_rng_channel_data *prtn_chan = &(pdevice->rtn_channel);
	struct vl53lb_hap_target_range_data *prtn_rng  =
		&(pdevice->rtn_targets.targets[0].range);
	struct vl53lb_hap_rng_channel_data *pref_chan = &(pdevice->rtn_channel);
	struct vl53lb_hap_target_range_data *pref_rng  =
		&(pdevice->ref_target.range);

	psums->silicon_temp_degc_start +=
		(int32_t)pmeta->silicon_temperature_degc_start;
	psums->silicon_temp_degc_end   +=
		(int32_t)pmeta->silicon_temperature_degc_end;

	psums->rtn_median_range_mm      += (int32_t)prtn_rng->median_range_mm;
	psums->rtn_median_range_snr     += (uint32_t)prtn_rng->median_range_snr;
	psums->rtn_effective_spad_count +=
		(uint32_t)prtn_chan->effective_spad_count;
	psums->rtn_rate_fractional_bits +=
		(uint32_t)pcommon->rate_fractional_bits;

	psums->ref_peak_rate_mcps_per_spad +=
		(uint32_t)pref_rng->peak_rate_mcps_per_spad;
	psums->ref_effective_spad_count +=
		(uint32_t)pref_chan->effective_spad_count;

	psums->ref_median_phase += pref_rng->median_phase;
	psums->rtn_median_phase += prtn_rng->median_phase;
}

void vl53lb_xc1_update_hist_sums(
	struct  vl53lb_hap_device_results  *pdevice,
	struct  vl53lb_xc1_algo            *palgo)
{

	uint32_t  b = 0U;

	struct  vl53lb_xc1_hist_sums_t  *psums  = &(palgo->hist_sums);

	psums->rtn_ambient_counter +=
		(uint64_t)pdevice->rtn_hist.events.hist__amb_window_events;

	for (b = 0U; b < VL53LB_DEF__RTN_HIST_MAX_BINS; b++) {
		psums->rtn_hist_bin[b] +=
			pdevice->rtn_hist.events.hist__bin_events[b];
		VL53LB_HAP_LOGD(
			"Rtn Hist Bin %u, Events %u, Sum %u\n",
			b,
			pdevice->rtn_hist.events.hist__bin_events[b],
			psums->rtn_hist_bin[b]);
	}
}

int32_t vl53lb_xc1_calc_range_means(
	uint32_t              valid_sample_count,
	struct  vl53lb_xc1_range_sums_t   *psums,
	struct  vl53lb_xc1_range_avg_t    *pavg)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  error_code  = VL53LB_HAP_NO_ERR;
	uint8_t  error_value = 0U;

	if (valid_sample_count < 2U) {

		if (valid_sample_count == 0U) {
			error_code  =
				(uint8_t)VL53LB_HAP_ERROR_NO_VALID_SAMPLES;
			error_value = 1U;
		} else {
			error_code  =
				(uint8_t)VL53LB_HAP_ERROR_ONLY_ONE_VALID_SAMPLE;
			error_value = 2U;
		}
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CALC_RANGE_MEANS,
			error_code,
			error_value);
		return status;
	}

	pavg->silicon_temp_degc_start =
		vl53lb_xc1_maths_div_and_clip_s32(
			psums->silicon_temp_degc_start,
			(int32_t)valid_sample_count,
			-40, 125);

	pavg->silicon_temp_degc_end =
		vl53lb_xc1_maths_div_and_clip_s32(
			psums->silicon_temp_degc_end,
			(int32_t)valid_sample_count,
			-40, 125);

	pavg->rtn_median_range_mm =
		vl53lb_xc1_maths_div_and_clip_s32(
			psums->rtn_median_range_mm,
			(int32_t)valid_sample_count,
			-0x8000, 0x7FFF);

	pavg->rtn_median_range_snr =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->rtn_median_range_snr,
			valid_sample_count,
			0x00FFFF);

	pavg->rtn_effective_spad_count =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->rtn_effective_spad_count,
			valid_sample_count,
			0x00FFFFU);

	pavg->rtn_rate_fractional_bits =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->rtn_rate_fractional_bits,
			valid_sample_count,
			0x1FU);

	pavg->ref_peak_rate_mcps_per_spad =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->ref_peak_rate_mcps_per_spad,
			valid_sample_count,
			0x00FFFFFFU);

	pavg->ref_effective_spad_count =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->ref_effective_spad_count,
			valid_sample_count,
			0x0003FFFFU);

	pavg->ref_median_phase =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->ref_median_phase,
			valid_sample_count,
			0x0003FFFF);

	pavg->rtn_median_phase =
		vl53lb_xc1_maths_div_and_clip_u32(
			psums->rtn_median_phase,
			valid_sample_count,
			0x0003FFFFU);

	return status;
}

uint32_t vl53lb_xc1_calc_amb_events_per_bin_frac(
	uint32_t  hist_ambient_counter,
	uint32_t  amb_events_per_bin_scaler)
{

	uint32_t amb_events_per_bin_frac =
		vl53lb_maths_mult_32x32_32(
			hist_ambient_counter,
			amb_events_per_bin_scaler,
			20U);

	if (amb_events_per_bin_frac > VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__MAX) {
		amb_events_per_bin_frac =
			VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__MAX;
		VL53LB_HAP_LOGD(
			"Clipped amb_events_per_bin_frac to %u\n",
			amb_events_per_bin_frac);
	}

	return amb_events_per_bin_frac;
}

int32_t vl53lb_xc1_calc_hist_means(
	uint32_t              valid_sample_count,
	struct  vl53lb_xc1_timing_t     *ptiming,
	struct  vl53lb_xc1_hist_sums_t  *psums,
	struct  vl53lb_xc1_hist_avg_t   *pavg)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint8_t  error_code  = VL53LB_HAP_NO_ERR;
	uint8_t  error_value = 0U;
	uint32_t b          = 0U;
	uint64_t bin_events = 0U;

	 if (valid_sample_count < 2U) {

		if (valid_sample_count == 0U) {
			error_code  =
				(uint8_t)VL53LB_HAP_ERROR_NO_VALID_SAMPLES;
			error_value = 1U;
		} else {
			error_code  =
				(uint8_t)VL53LB_HAP_ERROR_ONLY_ONE_VALID_SAMPLE;
			error_value = 2U;
		}
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CALC_HIST_MEANS,
			error_code,
			error_value);
		return status;
	}

	pavg->hist_no_of_bins = ptiming->hist_no_of_bins;
	pavg->bin_width_mm = ptiming->bin_width_mm;

	bin_events =
		vl53lb_xc1_maths_div_and_clip_u64(
			psums->rtn_ambient_counter << 4U,
			(uint64_t)valid_sample_count,
			0xFFFFFFFFU);

	pavg->rtn_ambient_counter = (uint32_t)bin_events;

	pavg->rtn_amb_events_per_bin =
		vl53lb_xc1_calc_amb_events_per_bin_frac(
			pavg->rtn_ambient_counter,
			ptiming->amb_events_per_bin_scaler);

	for (b = 0U; b < VL53LB_DEF__RTN_HIST_MAX_BINS; b++) {

		bin_events =
			vl53lb_xc1_maths_div_and_clip_u64(
				(uint64_t)psums->rtn_hist_bin[b] << 4U,
				(uint64_t)valid_sample_count,
				0x0FFFFFFFU);

		pavg->rtn_hist_bin[b] = (uint32_t)bin_events;
	}

	return status;
}

void vl53lb_xc1_calc_xtalk_rate_window(
	struct  vl53lb_xc1_algo            *palgo)
{

	uint32_t  ref_median_bin = 0U;

	struct  vl53lb_xc1_cfg_t           *pcfg    = &(palgo->cfg);
	struct  vl53lb_xc1_timing_t        *ptiming = &(palgo->timing);
	struct  vl53lb_xc1_window_t        *pwin    = &(palgo->window);

	ref_median_bin = palgo->rng_avg.ref_median_phase >> 10U;
	pwin->xtalk_median_bin = ref_median_bin;

	pwin->xtalk_rate_window_end =
		ref_median_bin + pcfg->cfg__rate_window_end_offset;

	if (pwin->xtalk_rate_window_end >= ptiming->hist_no_of_bins) {
		pwin->xtalk_rate_window_end = (ptiming->hist_no_of_bins - 1U);
		VL53LB_HAP_LOGD(
			"Clipped xtalk_rate_window_end to %u\n",
			pwin->xtalk_rate_window_end);
	}
}

void vl53lb_xc1_calc_events(
	struct  vl53lb_xc1_window_t       *pwindow,
	struct  vl53lb_xc1_hist_avg_t     *phist,
	struct  vl53lb_xc1_rate_events_t  *pevents)
{

	uint32_t b          = 0U;

	pevents->xtalk_max_bin_idx = 255U;
	pevents->xtalk_rng_events  = 0U;
	for (b = 0U; (b <= pwindow->xtalk_rate_window_end) &&
			(b < VL53LB_DEF__RTN_HIST_MAX_BINS); b++) {
		if (phist->rtn_hist_bin[b] > pevents->xtalk_rng_events) {
			pevents->xtalk_max_bin_idx = b;
			pevents->xtalk_rng_events  = phist->rtn_hist_bin[b];
		}
	}

	pevents->xtalk_sig_events = 0U;
	if (pevents->xtalk_rng_events > phist->rtn_amb_events_per_bin) {
		pevents->xtalk_sig_events = pevents->xtalk_rng_events -
						phist->rtn_amb_events_per_bin;
		VL53LB_HAP_LOGD(
			"Xtalk Max Bin %u, Events %u, Amb %u, Sig %u\n",
			pevents->xtalk_max_bin_idx,
			pevents->xtalk_rng_events,
			phist->rtn_amb_events_per_bin,
			pevents->xtalk_sig_events);
	}
}

int32_t vl53lb_xc1_calc_rate_char(
	struct  vl53lb_xc1_cfg_t          *pcfg,
	struct  vl53lb_xc1_timing_t       *ptiming,
	struct  vl53lb_xc1_rate_events_t  *pevents,
	struct  vl53lb_xc1_range_avg_t    *prng_avg,
	struct  vl53lb_xc1_rate_char_t    *pchar)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint32_t up_shift = 0U;

	if (ptiming->bin_duration_us < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO,
			(uint8_t)0);
		return status;
	}

	if (prng_avg->rtn_effective_spad_count < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CALC_RATE,
			(uint8_t)VL53LB_HAP_ERROR_RTN_EFFECTIVE_SPADS_IS_ZERO,
			(uint8_t)1);
		return status;
	}

	pchar->cal_select = ptiming->cal_select;

	up_shift = pcfg->cfg__rate_fractional_bits + 1U;
	pchar->xtalk_rate_mcps =
		vl53lb_maths_div_32x32_32(
			pevents->xtalk_sig_events,
			ptiming->bin_duration_us,
			up_shift);

	up_shift = 8U;
	pchar->xtalk_rate_mcps_per_spad =
		vl53lb_maths_div_32x32_32(
			pchar->xtalk_rate_mcps,
			prng_avg->rtn_effective_spad_count,
			up_shift);

	pchar->xtalk_rate_fractional_bits = pcfg->cfg__rate_fractional_bits;

	pchar->xtalk_silicon_temp_degc_start =
		prng_avg->silicon_temp_degc_start;
	pchar->xtalk_silicon_temp_degc_end   = prng_avg->silicon_temp_degc_end;

	return status;
}

void vl53lb_xc1_calc_rate_cal(
	struct  vl53lb_xc1_algo  *palgo)
{

	uint32_t  xtalk_rate = 0U;

	struct vl53lb_xc1_cfg_t          *pcfg  = &(palgo->cfg);
	struct vl53lb_xc1_rate_char_t    *prate = &(palgo->xr_char);

	struct vl53lb_hap_hist_pipe_cal_xtalk_rate  *pcal  = &(palgo->xr_cal);

	 xtalk_rate =
		VL53LB_MUL_32X32_32(
			pcfg->cfg__rate_max_mcps_per_spad,
			pcfg->cfg__rate_scaler,
			12U);

	pcal->mcps_per_spad_max = xtalk_rate;

	 xtalk_rate =
		VL53LB_MUL_32X32_32(
			prate->xtalk_rate_mcps_per_spad,
			pcfg->cfg__rate_scaler,
			12U);

	pcal->mcps_per_spad_min = xtalk_rate;

	xtalk_rate =
		VL53LB_MUL_32X32_32(
			prate->xtalk_rate_mcps_per_spad,
			pcfg->cfg__rate_scaler,
			12U);

	xtalk_rate += pcfg->cfg__rate_margin_mcps_per_spad;

	pcal->mcps_per_spad_default = xtalk_rate;

	pcal->mcps_frac_bits    = (uint8_t)prate->xtalk_rate_fractional_bits;
	pcal->silicon_temp_degc = (int8_t)prate->xtalk_silicon_temp_degc_end;
}

void vl53lb_xc1_calc_phase_shift(
	uint32_t                           ip_median_phase,
	uint32_t                           op_median_bin,
	struct  vl53lb_xc1_phase_shift_t  *pshift)
{

	pshift->op_median_phase =
		(int32_t)op_median_bin * (int32_t)VL53LB_DEF__XC1_PHASE__UNITY;
	pshift->op_median_phase += (int32_t)VL53LB_DEF__XC1_PHASE__ROUND;

	pshift->phase_shift =
		(int32_t)ip_median_phase - pshift->op_median_phase;

	pshift->phase_shift_bin =
		pshift->phase_shift / (int32_t)VL53LB_DEF__XC1_PHASE__UNITY;

	pshift->phase_shift_frac = pshift->phase_shift;
	pshift->phase_shift_frac -= (pshift->phase_shift_bin *
					(int32_t)VL53LB_DEF__XC1_PHASE__UNITY);

	if (pshift->phase_shift_frac < 0) {
		pshift->phase_shift_bin -= 1;
		pshift->phase_shift_frac +=
					(int32_t)VL53LB_DEF__XC1_PHASE__UNITY;
	}
}

int32_t vl53lb_xc1_hist_linear_interp(
	int32_t   xd,
	int32_t   y0,
	int32_t   y1)
{

	int32_t  interp_y     = y1 - y0;
	int64_t  interp_mult  = 0;
	int64_t  interp_value = 0;

	interp_mult = VL53LB_MULS_32X32_64(xd, interp_y);
	interp_mult >>= (int64_t)VL53LB_DEF__XC1_PHASE__FRAC_BITS;
	interp_value = y0 + interp_mult;

	if (interp_value > (int64_t)VL53LB_DEF__XC1_HIST_BIN_EVENTS__MAX) {
		interp_value = (int64_t)VL53LB_DEF__XC1_HIST_BIN_EVENTS__MAX;
		VL53LB_HAP_LOGD(
			"Clipped interp_value to %ld\n",
			interp_value);
	}
	if (interp_value < 0) {
		interp_value = 0;
		VL53LB_HAP_LOGD(
			"Clipped interp_value to %ld\n",
			interp_value);
	}

	return (int32_t)interp_value;
}

void vl53lb_xc1_hist_shift(
	uint32_t                           op_median_bin,
	struct  vl53lb_xc1_hist_avg_t     *pavg,
	struct  vl53lb_xc1_phase_shift_t  *pphase,
	struct  vl53lb_xc1_hist_avg_t     *pshifted)
{

	int32_t  b = 0;
	int32_t  s = 0;
	int32_t  no_of_bins = (int32_t)pavg->hist_no_of_bins;
	int32_t  max_idx = no_of_bins - 1;
	uint32_t events = 0U;

	uint32_t amb_events_per_bin = pavg->rtn_amb_events_per_bin;

	if (no_of_bins > (int32_t)VL53LB_DEF__RTN_HIST_MAX_BINS) {
		no_of_bins = (int32_t)VL53LB_DEF__RTN_HIST_MAX_BINS;
		max_idx = no_of_bins - 1;
	}

	vl53lb_xc1_calc_phase_shift(
		pavg->median_phase,
		op_median_bin,
		pphase);

	pshifted->hist_no_of_bins = pavg->hist_no_of_bins;
	pshifted->bin_width_mm = pavg->bin_width_mm;
	pshifted->median_phase = (uint32_t)pphase->op_median_phase;
	pshifted->rtn_ambient_counter = 0U;
	pshifted->rtn_amb_events_per_bin = 0U;

	for (b = 0; b < (int32_t)VL53LB_DEF__RTN_HIST_MAX_BINS; b++) {

		s = b + pphase->phase_shift_bin;

		if (s < 0) {
			events = pavg->rtn_hist_bin[0];
			VL53LB_HAP_LOGD(
				"Bin %d, Shift %d, Src %d - below min\n",
				b,
				pphase->phase_shift_bin,
				s);
		} else if (s >= max_idx) {
			events = pavg->rtn_hist_bin[max_idx];
			VL53LB_HAP_LOGD(
				"Bin %d, Shift %d, Src %d - above max\n",
				b,
				pphase->phase_shift_bin,
				s);
		} else {
			events =
				(uint32_t)vl53lb_xc1_hist_linear_interp(
					pphase->phase_shift_frac,
					(int32_t)pavg->rtn_hist_bin[s],
					(int32_t)pavg->rtn_hist_bin[s+1]);
			VL53LB_HAP_LOGD(
				"Bin %d, Shift %d, Src %d, Frac %d, Events %u\n",
				b,
				pphase->phase_shift_bin,
				s,
				pphase->phase_shift_frac,
				events);
		}

		if (events > amb_events_per_bin) {
			events -= amb_events_per_bin;
			VL53LB_HAP_LOGD(
				"Amb %u, Sig %u\n",
				amb_events_per_bin,
				events);
		} else {
			events = 0U;
			VL53LB_HAP_LOGD(
				"Amb %u, Sig clipped to %u\n",
				amb_events_per_bin,
				events);
		}

		pshifted->rtn_hist_bin[b] = events;
	}
}

void vl53lb_xc1_calc_shape_clear(
	uint32_t                                      median_bin,
	uint32_t                                    bin_width_mm,
	struct  vl53lb_xc1_shape_char_t                *pxs_char,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape    *pxs_cal)
{

	memset(pxs_char, 0U, sizeof(struct vl53lb_xc1_shape_char_t));
	memset(pxs_cal,  0U, sizeof(struct vl53lb_hap_hist_pipe_cal_xtalk_shape));

	pxs_char->shape_no_of_bins = VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS;
	pxs_char->shape_bin_width_mm = bin_width_mm;
	pxs_char->shape_median_phase =
		median_bin << VL53LB_DEF__XC1_PHASE__FRAC_BITS;
	pxs_char->shape_median_phase += VL53LB_DEF__XC1_PHASE__ROUND;
}

void vl53lb_xc1_calc_shape_char(
	struct  vl53lb_xc1_hist_avg_t    *phist,
	struct  vl53lb_xc1_shape_char_t  *pshape)
{

	uint32_t b = 0U;
	uint32_t no_of_bins = phist->hist_no_of_bins;
	uint32_t max_events = 0U;
	uint64_t tmp64u = 0U;

	if (no_of_bins > VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS) {
		no_of_bins = VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS;
		VL53LB_HAP_LOGD("Clipped no_of_bins to %u\n", no_of_bins);
	}

	pshape->shape_no_of_bins = no_of_bins;
	pshape->shape_bin_width_mm = phist->bin_width_mm;
	pshape->shape_median_phase = phist->median_phase;

	max_events = 0U;
	for (b = 0U; b < no_of_bins; b++) {
		if (phist->rtn_hist_bin[b] > max_events) {
			max_events = phist->rtn_hist_bin[b];
			VL53LB_HAP_LOGD(
				"New Max Events %u in Bin %u\n",
				max_events,
				b);
		}
	}

	for (b = 0U; b < VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS; b++) {
		pshape->shape_bin_data[b] = 0U;
		if (b < no_of_bins && max_events > 0U) {
			tmp64u = (uint64_t)phist->rtn_hist_bin[b];
			tmp64u <<= VL53LB_DEF__XC1_SHAPE_BIN__FRAC_BITS;
			tmp64u =
			VL53LB_DIV_64D64_64(tmp64u, (uint64_t)max_events);

			if (tmp64u > (uint64_t)VL53LB_DEF__XC1_SHAPE_BIN__MAX) {
				tmp64u =
				(uint64_t)VL53LB_DEF__XC1_SHAPE_BIN__MAX;
				VL53LB_HAP_LOGD(
					"Clipped shape bin %u to %llu\n",
					b,
					tmp64u);
			}

			pshape->shape_bin_data[b] = (uint32_t)tmp64u;
		}
	}
}

void vl53lb_xc1_calc_shape_log(
	struct  vl53lb_xc1_shape_char_t    *pshape,
	struct  vl53lb_xc1_shape_log_t   *plog)
{

	uint32_t b = 0U;
	uint32_t no_of_bins = pshape->shape_no_of_bins;

	if (no_of_bins > VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS) {
		no_of_bins = VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS;
		VL53LB_HAP_LOGD(
			"Clipped no_of_bins to %u\n",
			no_of_bins);
	}

	plog->shape_no_of_bins = no_of_bins;
	plog->shape_bin_width_mm = pshape->shape_bin_width_mm;
	plog->shape_median_phase = pshape->shape_median_phase;

	for (b = 0U; b < VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS; b++) {

		plog->shape_bin_data[b] = VL53LB_DEF__XC1_MATHS_LN_LUT_LOG_MIN;
		if (b < no_of_bins) {
			plog->shape_bin_data[b] =
			vl53lb_xc1_maths_ln((int32_t)pshape->shape_bin_data[b]);
			VL53LB_HAP_LOGD(
				"Shape Bin %u, Data %u, Log %d\n",
				b,
				pshape->shape_bin_data[b],
				plog->shape_bin_data[b]);
		}
	}
}

void vl53lb_xc1_calc_xtalk_leaky_windows(
	struct  vl53lb_xc1_cfg_t         *pcfg,
	struct  vl53lb_xc1_shape_char_t  *pshape,
	struct  vl53lb_xc1_window_t      *pwindow)
{

	uint32_t i   = 0U;
	uint32_t bin = 0U;

	pwindow->xtalk_leaky0_window_bins[0] = pcfg->cfg__shape_lut_size;
	pwindow->xtalk_leaky1_window_bins[1] = 92U;

	for (i = 0U; i < VL53LB_DEF__XC1_SHAPE_WINDOWS_SIZE; i++) {
		bin  = (uint32_t)pcfg->cfg__leaky_windows_mm[i] << 7U;
		bin /= (uint32_t)pshape->shape_bin_width_mm;
		bin += (uint32_t)pcfg->cfg__shape_median_bin;

		if (i > 0) {
			pwindow->xtalk_leaky1_window_bins[0] = bin;
			VL53LB_HAP_LOGD(
				"Leaky1 Window %u, Bin %u\n",
				i,
				bin);
		} else {
			pwindow->xtalk_leaky0_window_bins[1] = bin;
			VL53LB_HAP_LOGD(
				"Leaky0 Window %u, Bin %u\n",
				i,
				bin);
		}
	}
}

int32_t vl53lb_xc1_shape_leaky_fit(
	uint32_t                           x_adjust,
	uint32_t                           window_start,
	uint32_t                           window_end,
	struct  vl53lb_xc1_shape_log_t    *pshape,
	struct  vl53lb_xc1_linreg_data_t  *pdata,
	struct  vl53lb_xc1_linreg_op_t    *pop)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint32_t i  = 0U;
	int32_t  x  = 0;
	int32_t  y  = 0;
	int32_t  r32 = 0;

	int64_t  r64 = 0;

	int64_t  m   = 0;

	int32_t  c   = 0;

	memset(pdata, 0U, sizeof(struct vl53lb_xc1_linreg_data_t));
	memset(pop,   0U, sizeof(struct vl53lb_xc1_linreg_op_t));

	pdata->n = 0;

	for (i = window_start; i <= window_end; i++) {

		x = (int32_t)i - (int32_t)x_adjust;
		y = pshape->shape_bin_data[i];

		if (y > VL53LB_DEF__XC1_MATHS_LN_LUT_LOG_MIN) {
			pdata->sum_x  += x;
			pdata->sum_x2 += (x * x);
			pdata->sum_xy += (x * y);
			pdata->sum_y  += y;
			pdata->n += 1;
		}
	}

	pdata->denom = (pdata->n * pdata->sum_x2);
	pdata->denom -= (pdata->sum_x * pdata->sum_x);

	r64 = (int64_t)(pdata->denom / 2);

	if (pdata->denom != 0) {

		m = (int64_t)pdata->n * (int64_t)pdata->sum_xy;
		m -= VL53LB_MULS_32X32_64(pdata->sum_x, pdata->sum_y);

		m = (m >= 0) ? (m + r64) : (m - r64);

		m = VL53LB_DIVS_64D64_64(m, (int64_t)pdata->denom);

		pop->fit_m = (int32_t)m;

		c = pdata->sum_y - (pop->fit_m * pdata->sum_x);

		r32 = (int32_t)(pdata->n / 2);
		c =  (c >= 0) ? (c + r32) : (c - r32);
		c /= pdata->n;

		pop->fit_c = (int32_t)c;
	}

	return status;
}

void vl53lb_xc1_update_leaky_init(
	uint32_t                                       idx,
	struct  vl53lb_xc1_linreg_op_t                *pfit,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *pcal)
{

	uint32_t tmp32u = 0U;

	tmp32u = (uint32_t)vl53lb_xc1_maths_exp(pfit->fit_c);
	tmp32u += (1U << 7U);
	tmp32u >>= 8U;

	if (tmp32u > VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__MAX) {
		tmp32u = VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__MAX;
		VL53LB_HAP_LOGD(
			"Clipped leaky_init to %u\n",
			tmp32u);
	}

	pcal->leaky_init[idx] = (uint16_t)tmp32u;
}

void vl53lb_xc1_update_leaky_coeff(
	uint32_t                                       idx,
	struct  vl53lb_xc1_linreg_op_t                *pfit,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *pcal)
{

	uint32_t tmp32u = 0U;

	tmp32u = (uint32_t)vl53lb_xc1_maths_exp(pfit->fit_m);
	tmp32u += (1U << 15U);
	tmp32u >>= 16U;

	if (tmp32u > VL53LB_DEF__XC1_SHAPE_LEAKY_COEFF__MAX) {
		tmp32u = VL53LB_DEF__XC1_SHAPE_LEAKY_COEFF__MAX;
		VL53LB_HAP_LOGD(
			"Clipped leaky_coeff to %u\n",
			tmp32u);
	}

	pcal->leaky_coeff[idx] = (uint8_t)tmp32u;
}

int32_t vl53lb_xc1_shape_encode(
	struct  vl53lb_xc1_cfg_t          *pcfg,
	struct  vl53lb_xc1_window_t       *pwindow,
	struct  vl53lb_xc1_shape_char_t     *pxs_op,
	struct  vl53lb_xc1_shape_log_t    *pxs_log,
	struct  vl53lb_xc1_linreg_data_t  *pfit_tmp,
	struct  vl53lb_xc1_linreg_op_t    *pfit_op0,
	struct  vl53lb_xc1_linreg_op_t    *pfit_op1,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape    *pcal)
{

	int32_t  status = VL53LB_XC1_NO_ERROR;
	uint32_t i      = 0U;
	uint32_t tmp32u = 0U;

	vl53lb_xc1_calc_shape_log(
		pxs_op,
		pxs_log);

	vl53lb_xc1_calc_xtalk_leaky_windows(
		pcfg,
		pxs_op,
		pwindow);

	status =
		vl53lb_xc1_shape_leaky_fit(
			(uint32_t)pcfg->cfg__shape_lut_size,
			pwindow->xtalk_leaky0_window_bins[0],
			pwindow->xtalk_leaky0_window_bins[1],
			pxs_log,
			pfit_tmp,
			pfit_op0);

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Failed leaky0 fit\n");
		return status;
	}

	status =
		vl53lb_xc1_shape_leaky_fit(
			(uint32_t)pcfg->cfg__shape_lut_size,
			pwindow->xtalk_leaky1_window_bins[0],
			pwindow->xtalk_leaky1_window_bins[1],
			pxs_log,
			pfit_tmp,
			pfit_op1);

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Failed leaky1 fit\n");
		return status;
	}

	pcal->lut_size = (uint8_t)pcfg->cfg__shape_lut_size;
	pcal->lut_median_bin = (uint8_t)pcfg->cfg__shape_median_bin;

	for (i = 0U; i < VL53LB_DEF__SHAPE_LUT_SIZE; i++) {

		tmp32u = (pxs_op->shape_bin_data[i] + (1U << 15U)) >> 16U;

		if (tmp32u > VL53LB_DEF__XC1_SHAPE_LUT_DATA__MAX) {
			tmp32u = VL53LB_DEF__XC1_SHAPE_LUT_DATA__MAX;
			VL53LB_HAP_LOGD(
				"Clipped lut_data[%u] to %u\n",
				i,
				tmp32u);
		}
		if (tmp32u < VL53LB_DEF__XC1_SHAPE_LUT_DATA__MIN) {
			tmp32u = VL53LB_DEF__XC1_SHAPE_LUT_DATA__MIN;
			VL53LB_HAP_LOGD(
				"Clipped lut_data[%u] to %u\n",
				i,
				tmp32u);
		}

		pcal->lut_data[i] = (uint8_t)tmp32u;
	}

	tmp32u = pxs_op->shape_bin_data[pcfg->cfg__shape_lut_size];
	tmp32u += (1U << 7U);
	tmp32u >>= 8U;

	if (tmp32u > VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__MAX) {
		tmp32u = VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__MAX;
		VL53LB_HAP_LOGD(
			"Clipped leaky_init to %u\n",
			tmp32u);
	}
	pcal->leaky_init[0] = (uint16_t)tmp32u;
	vl53lb_xc1_update_leaky_coeff(0U, pfit_op0, pcal);

	vl53lb_xc1_update_leaky_init(1U, pfit_op1, pcal);
	vl53lb_xc1_update_leaky_coeff(1U, pfit_op1, pcal);

	return status;
}

void vl53lb_xc1_shape_decode(
	uint32_t                                       bin_width_mm,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *plut,
	struct  vl53lb_xc1_shape_char_t               *pshape)
{

	uint32_t  b = 0U;
	uint32_t  lut_size = 0U;

	uint32_t xtalk_leaky0 = 0U;

	uint32_t xtalk_leaky1 = 0U;

	uint32_t xtalk_y1     = 0U;

	lut_size = (uint32_t)plut->lut_size;
	if (lut_size > VL53LB_DEF__SHAPE_LUT_SIZE) {
		lut_size = VL53LB_DEF__SHAPE_LUT_SIZE;
		VL53LB_HAP_LOGD("Clipping Shape LUT size\n");
	}

	pshape->shape_no_of_bins   = VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS;
	pshape->shape_bin_width_mm = bin_width_mm;

	pshape->shape_median_phase =
		plut->lut_median_bin * VL53LB_DEF__XC1_PHASE__UNITY;
	pshape->shape_median_phase += VL53LB_DEF__XC1_PHASE__ROUND;

	for (b = 0U ;  b < VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS; b++) {

		if (b < lut_size) {

			xtalk_y1 = (uint32_t)plut->lut_data[b] << 16U;
			VL53LB_HAP_LOGD(
				"Bin %u, Lut Data %u, Y1 %u\n",
				b,
				plut->lut_data[b],
				xtalk_y1);

		} else {

			if (b == lut_size) {

				xtalk_leaky0 =
					(uint32_t)plut->leaky_init[0] << 8U;
				xtalk_leaky1 =
					(uint32_t)plut->leaky_init[1] << 8U;

			} else {

				xtalk_leaky0 =
					VL53LB_MUL_32X32_32(
						xtalk_leaky0,
						(uint32_t)plut->leaky_coeff[0],
						8U);

				xtalk_leaky1 =
					VL53LB_MUL_32X32_32(
						xtalk_leaky1,
						(uint32_t)plut->leaky_coeff[1],
						8U);
			}

			xtalk_y1 = xtalk_leaky0 + xtalk_leaky1;

			if (xtalk_y1 > VL53LB_DEF__XC1_SHAPE_BIN__MAX) {
				xtalk_y1 = VL53LB_DEF__XC1_SHAPE_BIN__MAX;
				VL53LB_HAP_LOGD(
					"Clipped shape bin %u to %u\n",
					b,
					xtalk_y1);
			}
		}

		pshape->shape_bin_data[b] = xtalk_y1;
	}
}
