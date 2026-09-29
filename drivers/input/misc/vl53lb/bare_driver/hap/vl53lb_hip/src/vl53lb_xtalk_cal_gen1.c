/*******************************************************************************
* @file    vl53lb_xtalk_cal_gen1.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_xc1_luts.h"
#include "vl53lb_xc1_errors.h"
#include "vl53lb_maths.h"
#include "vl53lb_xc1_version.h"
#include "vl53lb_xc1_checkers.h"
#include "vl53lb_xc1_config.h"
#include "vl53lb_xc1_mapper.h"
#include "vl53lb_xc1_internal.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_xtalk_cal_gen1.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_xc1_get_version(
		struct vl53lb_version *pversion)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_XC1_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_XC1_DEF__VERSION__MINOR;
	pversion->build = VL53LB_XC1_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_XC1_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_xc1_set_defaults(
	struct  vl53lb_xc1_algo  *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	vl53lb_xc1_set_ip_defaults(&(palgo->ip));
	vl53lb_xc1_set_cfg_defaults(&(palgo->cfg));

	return status;
}

int32_t vl53lb_xc1_set_mode(
	uint32_t                  xtalk_cal__mode,
	struct  vl53lb_xc1_algo  *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__SET_MODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if ((xtalk_cal__mode != VL53LB_XTALK_CAL_MODE__RATE_ONLY) &&
		(xtalk_cal__mode != VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__SET_MODE,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_CFG_PARM,
			(uint8_t)2U);
		return status;
	}

	palgo->cfg.cfg__mode = xtalk_cal__mode;

	return status;
}

int32_t vl53lb_xc1_set_input(
	int16_t                    cal_distance_mm,
	uint16_t                   cal_reflectance_pc,
	struct  vl53lb_xc1_algo  *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__SET_INPUT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	palgo->ip.cal__distance_mm  = (int16_t)cal_distance_mm;
	palgo->ip.cal__reflectance_pc  = (uint16_t)cal_reflectance_pc;

	status =
		vl53lb_xc1_check_algo_input(
			VL53LB_XC1_FUNC_ID__SET_INPUT,
			&(palgo->ip));

	return status;
}

int32_t vl53lb_xc1_set_min_valid_samples(
	uint32_t                   cfg__min_valid_cal_samples,
	uint32_t                   cfg__min_valid_mon_samples,
	struct  vl53lb_xc1_algo  *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__SET_MIN_VALID_SAMPLES,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	palgo->cfg.cfg__min_valid_cal_samples = cfg__min_valid_cal_samples;
	palgo->cfg.cfg__min_valid_mon_samples = cfg__min_valid_mon_samples;

	return status;
}

int32_t vl53lb_xc1_set_xtalk_margin(
	uint32_t                   cfg__rate_fractional_bits,
	uint32_t                   cfg__rate_scaler,
	uint32_t                   cfg__rate_margin_mcps_per_spad,
	uint32_t                   cfg__rate_max_mcps_per_spad,
	uint32_t                   cfg__rate_min_mcps_per_spad,
	struct  vl53lb_xc1_algo  *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__SET_XTALK_MARGIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	palgo->cfg.cfg__rate_fractional_bits      = cfg__rate_fractional_bits;
	palgo->cfg.cfg__rate_scaler               = cfg__rate_scaler;
	palgo->cfg.cfg__rate_margin_mcps_per_spad = cfg__rate_margin_mcps_per_spad;
	palgo->cfg.cfg__rate_max_mcps_per_spad    = cfg__rate_max_mcps_per_spad;
	palgo->cfg.cfg__rate_min_mcps_per_spad    = cfg__rate_min_mcps_per_spad;

	status =
		vl53lb_xc1_check_algo_config(
			VL53LB_XC1_FUNC_ID__SET_XTALK_MARGIN,
			&(palgo->cfg));

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_init(
	struct  vl53lb_xc1_algo           *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	vl53lb_xc1_clear(palgo);

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_update(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_algo           *palgo)
{

	int32_t status   = VL53LB_XC1_NO_ERROR;
	int32_t is_valid = 0;
	struct vl53lb_hap_device_cfg       *pdevice_cfg = NULL;
	struct vl53lb_hap_device_results   *pdevice_res = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__UPDATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__UPDATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	status =
		vl53lb_xc1_check_device_results(
			VL53LB_XC1_FUNC_ID__UPDATE,
			&(pdevice->results));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Device Results check failed\n");
		return status;
	}

	status =
		vl53lb_xc1_check_device_config(
			VL53LB_XC1_FUNC_ID__UPDATE,
			&(pdevice->cfg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Device Config check failed\n");
		return status;
	}

	status =
		vl53lb_xc1_check_algo_config(
			VL53LB_XC1_FUNC_ID__UPDATE,
			&(palgo->cfg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Config check failed\n");
		return status;
	}

	status =
		vl53lb_xc1_check_algo_input(
			VL53LB_XC1_FUNC_ID__UPDATE,
			&(palgo->ip));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Input check failed\n");
		return status;
	}

	pdevice_cfg = &(pdevice->cfg);
	pdevice_res = &(pdevice->results);

	vl53lb_xc1_calc_timing(
		pdevice_res,
		pdevice_cfg,
		&(palgo->timing));

	palgo->status.call_count += 1U;

	is_valid =
		vl53lb_xc1_is_stream_count_valid(
			&(pdevice->results.rng_meta),
			&(palgo->cfg),
			&(palgo->status));

	if (is_valid == 0) {
		palgo->status.cal_status = VL53LB_XTALK_CAL_STATUS__UPDATE_SKIP;
		return status;
	}

	if (palgo->cfg.cfg__mode == VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE) {

		is_valid =
			vl53lb_xc1_is_range_valid(
				pdevice,
				&(palgo->ip),
				&(palgo->cfg),
				&(palgo->status));

		if (is_valid == 0) {
			palgo->status.cal_status =
				VL53LB_XTALK_CAL_STATUS__UPDATE_INVALID;
			return status;
		}
	}

	palgo->status.cal_status = VL53LB_XTALK_CAL_STATUS__UPDATE_VALID;
	palgo->status.valid_sample_count += 1U;

	vl53lb_xc1_update_range_sums(
		pdevice_res,
		&(palgo->rng_sums));

	vl53lb_xc1_update_hist_sums(
		pdevice_res,
		palgo);

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_fini(
	struct  vl53lb_xc1_algo           *palgo)

{

	int32_t  status  = VL53LB_XC1_NO_ERROR;
	uint32_t valid_sample_count = 0U;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__FINI,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	status =
		vl53lb_xc1_check_algo_config(
			(uint8_t)VL53LB_XC1_FUNC_ID__FINI,
			&(palgo->cfg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Config check failed\n");
		return status;
	}

	status =
		vl53lb_xc1_check_algo_timing(
			(uint8_t)VL53LB_XC1_FUNC_ID__FINI,
			&(palgo->timing));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Timing check failed\n");
		return status;
	}

	palgo->err.algo_id          = VL53LB_XTALK_CAL_GEN1_ID;
	palgo->err.algo_func_id     = VL53LB_XC1_FUNC_ID__FINI;
	palgo->err.algo_error_code  = VL53LB_HAP_NO_ERR;
	palgo->err.algo_error_value = 0U;

	valid_sample_count = palgo->status.valid_sample_count;

	if (valid_sample_count < palgo->cfg.cfg__min_valid_cal_samples) {

		palgo->err.algo_error_code =
			VL53LB_HAP_ERROR_INSUFFICIENT_VALID_SAMPLES;
		palgo->err.algo_error_value = 2U;

		if (valid_sample_count == 0) {
			palgo->err.algo_error_code  =
				VL53LB_HAP_ERROR_NO_VALID_SAMPLES;
			palgo->err.algo_error_value = 3U;
		}

		if (valid_sample_count == 1) {
			palgo->err.algo_error_code  =
				VL53LB_HAP_ERROR_ONLY_ONE_VALID_SAMPLE;
			palgo->err.algo_error_value = 4U;
		}

		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__FINI,
			palgo->err.algo_error_code,
			palgo->err.algo_error_value);
		return status;
	}

	status =
		vl53lb_xc1_calc_range_means(
			valid_sample_count,
			&(palgo->rng_sums),
			&(palgo->rng_avg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Range means calc failed\n");
		return status;
	}

	status =
		vl53lb_xc1_calc_hist_means(
			valid_sample_count,
			&(palgo->timing),
			&(palgo->hist_sums),
			&(palgo->hist_avg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Hist means calc failed\n");
		return status;
	}

	palgo->hist_avg.median_phase = palgo->rng_avg.rtn_median_phase;

	vl53lb_xc1_calc_xtalk_rate_window(palgo);

	vl53lb_xc1_calc_events(
			&(palgo->window),
			&(palgo->hist_avg),
			&(palgo->xr_events));

	status =
		vl53lb_xc1_calc_rate_char(
			&(palgo->cfg),
			&(palgo->timing),
			&(palgo->xr_events),
			&(palgo->rng_avg),
			&(palgo->xr_char));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Rate char calc failed\n");
		return status;
	}

	vl53lb_xc1_calc_rate_cal(palgo);

	if (palgo->cfg.cfg__mode == VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE) {

		vl53lb_xc1_hist_shift(
			palgo->cfg.cfg__shape_median_bin,
			&(palgo->hist_avg),
			&(palgo->phase_shift),
			&(palgo->hist_shifted));

		vl53lb_xc1_calc_shape_char(
			&(palgo->hist_shifted),
			&(palgo->xs_char));

	} else {

		vl53lb_xc1_calc_shape_clear(
			palgo->cfg.cfg__shape_median_bin,
			palgo->hist_avg.bin_width_mm,
			&(palgo->xs_char),
			&(palgo->xs_cal));
		VL53LB_HAP_LOGD("Shape clear cal\n");
	}

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_monitor_update(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_algo           *palgo)
{

	int32_t status = VL53LB_XC1_NO_ERROR;
	int32_t is_valid = 0;

	struct  vl53lb_hap_rng_xtalk_data  *prng_xtalk = NULL;
	struct  vl53lb_xc1_status_t        *pstatus = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__MONITOR_UPDATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__MONITOR_UPDATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	status =
		vl53lb_xc1_check_algo_config(
			VL53LB_XC1_FUNC_ID__MONITOR_UPDATE,
			&(palgo->cfg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Config check failed\n");
		return status;
	}

	prng_xtalk = &(pdevice->results.rng_xtalk);
	pstatus = &(palgo->xm_status);

	pstatus->call_count += 1U;

	is_valid =
		vl53lb_xc1_is_stream_count_valid(
			&(pdevice->results.rng_meta),
			&(palgo->cfg),
			pstatus);

	if (is_valid == 0) {
		pstatus->cal_status = VL53LB_XTALK_CAL_STATUS__UPDATE_SKIP;
		return status;
	}

	if (prng_xtalk->xtalk_monitor_location == VL53LB_DEF__HIP_INVALID_BIN_LOCATION) {
		pstatus->cal_status = VL53LB_XTALK_CAL_STATUS__UPDATE_INVALID;
		return status;
	}

	pstatus->cal_status = VL53LB_XTALK_CAL_STATUS__UPDATE_VALID;
	pstatus->valid_sample_count += 1U;

	vl53lb_xc1_update_monitor_samples(
		(uint32_t)pdevice->cfg.timing.cal_select,
		prng_xtalk,
		&(palgo->xm_samples));

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_monitor_fini(
	struct  vl53lb_xc1_algo           *palgo)

{

	int32_t  status  = VL53LB_XC1_NO_ERROR;
	uint32_t valid_sample_count = 0U;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__MONITOR_FINI,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	status =
		vl53lb_xc1_check_algo_config(
			VL53LB_XC1_FUNC_ID__MONITOR_FINI,
			&(palgo->cfg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Config check failed\n");
		return status;
	}

	palgo->err.algo_id          = VL53LB_XTALK_CAL_GEN1_ID;
	palgo->err.algo_func_id     = VL53LB_XC1_FUNC_ID__MONITOR_FINI;
	palgo->err.algo_error_code  = VL53LB_HAP_NO_ERR;
	palgo->err.algo_error_value = 0U;

	valid_sample_count = palgo->xm_status.valid_sample_count;

	if (valid_sample_count < palgo->cfg.cfg__min_valid_mon_samples) {

		palgo->err.algo_error_code =
			VL53LB_HAP_ERROR_INSUFFICIENT_VALID_SAMPLES;
		palgo->err.algo_error_value = 2U;

		if (valid_sample_count == 0) {
			palgo->err.algo_error_code  =
				VL53LB_HAP_ERROR_NO_VALID_SAMPLES;
			palgo->err.algo_error_value = 3U;
		}

		if (valid_sample_count == 1) {
			palgo->err.algo_error_code  =
				VL53LB_HAP_ERROR_ONLY_ONE_VALID_SAMPLE;
			palgo->err.algo_error_value = 4U;
		}

		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__MONITOR_FINI,
			palgo->err.algo_error_code,
			palgo->err.algo_error_value);

		return status;
	}

	status =
		vl53lb_xc1_calc_monitor_stats(
			&(palgo->xm_samples),
			&(palgo->xm_char));

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_lut(
	struct  vl53lb_xc1_algo           *palgo)
{

	int32_t  status  = VL53LB_XC1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__LUT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	status =
		vl53lb_xc1_check_algo_config(
			VL53LB_XC1_FUNC_ID__LUT,
			&(palgo->cfg));

	if (status < VL53LB_XC1_NO_ERROR) {
		VL53LB_HAP_LOGD("Algo Config check failed\n");
		return status;
	}

	vl53lb_xc1_calc_rate_cal(palgo);

	if (palgo->cfg.cfg__mode == VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE) {

		if (palgo->xs_char.shape_bin_width_mm < 1U) {
			status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
				(uint8_t)VL53LB_XC1_FUNC_ID__LUT,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)2U);
			return status;
		}

		status =
			vl53lb_xc1_shape_encode(
				&(palgo->cfg),
				&(palgo->window),
				&(palgo->xs_char),
				&(palgo->xs_log),
				&(palgo->lin_reg_tmp),
				&(palgo->lin_reg_op0),
				&(palgo->lin_reg_op1),
				&(palgo->xs_cal));

		if (status < VL53LB_XC1_NO_ERROR) {
			VL53LB_HAP_LOGD("Shape encode failed\n");
			return status;
		}

		vl53lb_xc1_shape_decode(
			palgo->xs_char.shape_bin_width_mm,
			&(palgo->xs_cal),
			&(palgo->xs_decoded));
	}

	return status;
}

int32_t vl53lb_xtalk_cal_gen1_copy(
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_xc1_algo           *palgo)
{

	int32_t  status  = VL53LB_XC1_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__COPY,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__COPY,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	memcpy(
		&(pdevice->cfg.xtalk_rate),
		&(palgo->xr_cal),
		sizeof(struct vl53lb_hap_hist_pipe_cal_xtalk_rate));

	memcpy(
		&(pdevice->cfg.xtalk_shape),
		&(palgo->xs_cal),
		sizeof(struct vl53lb_hap_hist_pipe_cal_xtalk_shape));

	return status;
}

uint32_t vl53lb_xc1_calc_char_buffer_size(
	uint32_t data_en)
{

	uint32_t sz_bytes = 0U;

	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__RATE) > 0U) {
		sz_bytes += VL53LB_DEF__XC1_CHAR_DATA_RATE_BUF_SZ;
		VL53LB_HAP_LOGD("Rate enabled\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__MONITOR) > 0U) {
		sz_bytes += VL53LB_DEF__XC1_CHAR_DATA_MONITOR_BUF_SZ;
		VL53LB_HAP_LOGD("Monitor enabled\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__SHAPE) > 0U) {
		sz_bytes += VL53LB_DEF__XC1_CHAR_DATA_SHAPE_BUF_SZ;
		VL53LB_HAP_LOGD("Shape enabled\n");
	}

	return sz_bytes;
}

int32_t vl53lb_xc1_char_data_encode_buffer(
	uint32_t                    data_en,
	struct  vl53lb_xc1_algo   *palgo,
	uint8_t                    *pbuff,
	uint32_t                    buff_size)
{

	int32_t  status   = VL53LB_XC1_NO_ERROR;
	uint32_t sz_bytes = 0U;
	uint32_t index    = 0U;
	uint8_t *p_buff   = NULL;

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHAR_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}
	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHAR_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	sz_bytes = vl53lb_xc1_calc_char_buffer_size(data_en);

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid -Enables: %u, Expected: %u, Actual: %u\n",
			data_en, sz_bytes, buff_size);
		status =
			vl53lb_hap_error_handler(
				(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
				(uint8_t)VL53LB_XC1_FUNC_ID__CHAR_ENCODE_BUF,
				(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
				(uint8_t)3U);
		return status;
	}

	index = 0U;
	p_buff = pbuff;

	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__RATE) > 0U) {
		index +=
			vl53lb_xc1_xtalk_rate_char_encode(
				&(palgo->xr_char),
				&p_buff[index]);
		VL53LB_HAP_LOGD("Rate encoded\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__MONITOR) > 0U) {
		index +=
		vl53lb_xc1_xtalk_mon_char_encode(
			&(palgo->xm_char),
			&p_buff[index]);
		VL53LB_HAP_LOGD("Monitor encoded\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__SHAPE) > 0U) {
		(void)vl53lb_xc1_xtalk_shape_char_encode(
			&(palgo->xs_char),
			&p_buff[index]);
		VL53LB_HAP_LOGD("Shape encoded\n");
	}

	return status;
}

int32_t vl53lb_xc1_char_data_decode_buffer(
	uint32_t                    data_en,
	uint8_t                    *pbuff,
	uint32_t                    buff_size,
	struct  vl53lb_xc1_algo   *palgo)
{

	int32_t   status   = VL53LB_XC1_NO_ERROR;
	uint32_t  sz_bytes = 0U;
	uint32_t  index    = 0U;
	uint8_t  *p_buff   = NULL;

	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHAR_DECODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	sz_bytes = vl53lb_xc1_calc_char_buffer_size(data_en);

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Data Enables: %u, Expected: %u, Actual: %u\n",
			data_en, sz_bytes, buff_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHAR_DECODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)2U);
		return status;
	}
	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CHAR_DECODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3U);
		return status;
	}

	index = 0U;
	p_buff = pbuff;

	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__RATE) > 0U) {
		index +=
			vl53lb_xc1_xtalk_rate_char_decode(
				&p_buff[index],
				&(palgo->xr_char));
		VL53LB_HAP_LOGD("Rate decoded\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__MONITOR) > 0U) {
		index +=
			vl53lb_xc1_xtalk_mon_char_decode(
				&p_buff[index],
				&(palgo->xm_char));
		VL53LB_HAP_LOGD("Monitor decoded\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__SHAPE) > 0U) {
		(void)vl53lb_xc1_xtalk_shape_char_decode(
				&p_buff[index],
				&(palgo->xs_char));
		VL53LB_HAP_LOGD("Shape decoded\n");
	}

	return status;
}

uint32_t vl53lb_xc1_calc_cal_buffer_size(
	uint32_t data_en)
{

	uint32_t sz_bytes = 0U;

	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__RATE) > 0U) {
		sz_bytes += VL53LB_DEF__XC1_CAL_DATA_RATE_BUF_SZ;
		VL53LB_HAP_LOGD("Rate enabled\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__SHAPE) > 0U) {
		sz_bytes += VL53LB_DEF__XC1_CAL_DATA_SHAPE_BUF_SZ;
		VL53LB_HAP_LOGD("Shape enabled\n");
	}

	return sz_bytes;
}

int32_t vl53lb_xc1_cal_data_encode_buffer(
	uint32_t                    data_en,
	struct  vl53lb_xc1_algo   *palgo,
	uint8_t                    *pbuff,
	uint32_t                    buff_size)
{

	int32_t  status   = VL53LB_XC1_NO_ERROR;
	uint32_t sz_bytes = 0U;
	uint32_t index    = 0U;
	uint8_t *p_buff   = NULL;

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CAL_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}
	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CAL_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	sz_bytes = vl53lb_xc1_calc_cal_buffer_size(data_en);

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Data Enables: %u, Expected: %u, Actual: %u\n",
			data_en, sz_bytes, buff_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CAL_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)3U);
		return status;
	}

	index = 0U;
	p_buff = pbuff;

	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__RATE) > 0U) {
		index +=
			vl53lb_xc1_xtalk_rate_cal_encode(
				&(palgo->xr_cal),
				&p_buff[index]);
		VL53LB_HAP_LOGD("Rate encoded\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__SHAPE) > 0U) {
		(void)vl53lb_xc1_xtalk_shape_cal_encode(
			&(palgo->xs_cal),
			&p_buff[index]);
		VL53LB_HAP_LOGD("Shape encoded\n");
	}

	return status;
}

int32_t vl53lb_xc1_cal_data_decode_buffer(
	uint32_t                    data_en,
	uint8_t                    *pbuff,
	uint32_t                    buff_size,
	struct  vl53lb_xc1_algo   *palgo)
{

	int32_t   status   = VL53LB_XC1_NO_ERROR;
	uint32_t  sz_bytes = 0U;
	uint32_t  index    = 0U;
	uint8_t  *p_buff   = NULL;

	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CAL_DECODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	sz_bytes = vl53lb_xc1_calc_cal_buffer_size(data_en);

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Data Enables: %u, Expected: %u, Actual: %u\n",
			data_en, sz_bytes, buff_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CAL_DECODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)2U);
		return status;
	}
	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_XTALK_CAL_GEN1_ID,
			(uint8_t)VL53LB_XC1_FUNC_ID__CAL_DECODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3U);
		return status;
	}

	index = 0U;
	p_buff = pbuff;

	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__RATE) > 0U) {
		index +=
			vl53lb_xc1_xtalk_rate_cal_decode(
				&p_buff[index],
				&(palgo->xr_cal));
		VL53LB_HAP_LOGD("Rate decoded\n");
	}
	if ((data_en & VL53LB_XTALK_BUFFER_DATA_EN__SHAPE) > 0U) {
		(void)vl53lb_xc1_xtalk_shape_cal_decode(
			&p_buff[index],
			&(palgo->xs_cal));
		VL53LB_HAP_LOGD("Shape decoded\n");
	}

	return status;
}
