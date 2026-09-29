/*******************************************************************************
* @file    vl53lb_td_internal.c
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
#include "vl53lb_td_errors.h"
#include "vl53lb_td_defs.h"
#include "vl53lb_td_internal.h"
#include "vl53lb_hap_platform_log.h"

void vl53lb_td_set_cfg_defaults(
	struct  vl53lb_td_cfg_t  *pcfg)
{

	pcfg->td_max_zero_phase = 144U;

	pcfg->td_noise_sigma_multiplier = 32U;

	pcfg->td_amb_correction_factor = 3891U;

	pcfg->td_snr_safety_margin_factor = 3891U;

	pcfg->td_wrap_reflectance_pc = 100U;
}

int32_t vl53lb_td_check_input(
	uint32_t                        timing__req_tint_us,
	const struct  vl53lb_hap_algo_input  *pdevice,
	const struct  vl53lb_td_dev_t        *palgo)
{
	int32_t   status = VL53LB_TD_NO_ERROR;

	const struct  vl53lb_hap_timing               *ptiming       = NULL;
	const struct  vl53lb_hap_vcsel_timing         *pvcsel_timing = NULL;
	const struct  vl53lb_hap_calibration_offset   *pcal_offset   = NULL;
	const struct  vl53lb_hap_calibration_dss      *pcal_dss      = NULL;
	const struct  vl53lb_hap_req_pll_freq         *pfreq         = NULL;
	const struct  vl53lb_hap_hist_pipe_cfg        *phist_cfg     = NULL;
	const struct  vl53lb_td_cfg_t                 *palgo_cfg     = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0U);
		VL53LB_HAP_LOGD("failed with status %d\n", status);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		VL53LB_HAP_LOGD("failed with status %d\n", status);
		return status;
	}

	palgo_cfg = &(palgo->cfg);

	if (palgo_cfg->td_max_zero_phase > 4095U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_ALGO_CFG_PARM,
			(uint8_t)0U);
		VL53LB_HAP_LOGD("invalid td_max_zero_phase %u\n",
			(uint32_t)palgo_cfg->td_max_zero_phase);
		return status;
	}

	if (palgo_cfg->td_noise_sigma_multiplier > 255U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_ALGO_CFG_PARM,
			(uint8_t)1U);
		VL53LB_HAP_LOGD("invalid td_noise_sigma_multiplier %u\n",
			(uint32_t)palgo_cfg->td_noise_sigma_multiplier);
		return status;
	}

	if (palgo_cfg->td_amb_correction_factor > 8191U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_ALGO_CFG_PARM,
			(uint8_t)2U);
		VL53LB_HAP_LOGD("invalid td_amb_correction_factor %u\n",
			(uint32_t)palgo_cfg->td_amb_correction_factor);
		return status;
	}

	if ((palgo_cfg->td_snr_safety_margin_factor < 1U) ||
		(palgo_cfg->td_snr_safety_margin_factor > 8191U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_ALGO_CFG_PARM,
			(uint8_t)3U);
		VL53LB_HAP_LOGD("invalid td_snr_safety_margin_factor %u\n",
			(uint32_t)palgo_cfg->td_snr_safety_margin_factor);
		return status;
	}

	if ((palgo_cfg->td_wrap_reflectance_pc < 1U) ||
			(palgo_cfg->td_wrap_reflectance_pc > 100U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_ALGO_CFG_PARM,
			(uint8_t)4U);
		VL53LB_HAP_LOGD("invalid td_wrap_reflectance_pc %u\n",
			(uint32_t)palgo_cfg->td_wrap_reflectance_pc);
		return status;
	}

	pvcsel_timing = &(pdevice->cfg.vcsel_timing);

	if ((pvcsel_timing->tactive < 7U) ||
			(pvcsel_timing->tactive > 15U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)0U);
		VL53LB_HAP_LOGD("invalid tactive %u\n",
			(uint32_t)pvcsel_timing->tactive);
		return status;
	}

	if ((pvcsel_timing->ambient_window < 1U) ||
			(pvcsel_timing->ambient_window > 88U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)1U);
		VL53LB_HAP_LOGD("invalid ambient_window %u\n",
			(uint32_t)pvcsel_timing->ambient_window);
		return status;
	}

	if ((pvcsel_timing->pulse_width < 1U) ||
			(pvcsel_timing->pulse_width > 4U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)2U);
		VL53LB_HAP_LOGD("invalid pulse_width %u\n",
			(uint32_t)pvcsel_timing->pulse_width);
		return status;
	}

	if (pvcsel_timing->histo_bin_width > 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)3U);
		VL53LB_HAP_LOGD("invalid histo_bin_width %u\n",
			(uint32_t)pvcsel_timing->histo_bin_width);
		return status;
	}

	if ((pvcsel_timing->ranging_window_multiple < 3U) ||
			(pvcsel_timing->ranging_window_multiple > 7U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)4U);
		VL53LB_HAP_LOGD("invalid ranging_window_multiple %u\n",
			(uint32_t)pvcsel_timing->ranging_window_multiple);
		return status;
	}

	if (pvcsel_timing->tamb_deadtime > 8U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)5U);
		VL53LB_HAP_LOGD("invalid tamb_deadtime %u\n",
			(uint32_t)pvcsel_timing->tamb_deadtime);
		return status;
	}

	ptiming = &(pdevice->cfg.timing);

	if (ptiming->cal_select > 2U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)6U);
		VL53LB_HAP_LOGD("invalid cal_select %u\n",
			(uint32_t)ptiming->cal_select);
		return status;
	}

	if ((timing__req_tint_us < 100U) ||
			(timing__req_tint_us > 1000000U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)7U);
		VL53LB_HAP_LOGD("invalid req_tint %u\n",
			(uint32_t)timing__req_tint_us);
		return status;
	}

	pfreq = &(pdevice->cfg.pll_freq);
	if ((pfreq->req_pll_freq_mhz < 20000U) ||
			(pfreq->req_pll_freq_mhz > 64000U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)8U);
		VL53LB_HAP_LOGD("invalid req_pll_freq_mhz %u\n",
			(uint32_t)pfreq->req_pll_freq_mhz);
		return status;
	}

	phist_cfg = &(pdevice->cfg.hist_pipe_cfg);

	if ((phist_cfg->corr_snr_thresh < 1U) ||
			(phist_cfg->corr_snr_thresh > 2047U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CFG_PARM,
			(uint8_t)9U);
		VL53LB_HAP_LOGD("invalid corr_snr_thresh %u\n",
			(uint32_t)phist_cfg->corr_snr_thresh);
		return status;
	}

	pcal_offset = &(pdevice->cal.cal_offset);

	if (pcal_offset->distance_mm < 1) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CAL_PARM,
			(uint8_t)0U);
		VL53LB_HAP_LOGD("invalid distance_mm %d\n",
			(int32_t)pcal_offset->distance_mm);
		return status;
	}

	if (pcal_offset->reflectance_pc < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CAL_PARM,
			(uint8_t)1U);
		VL53LB_HAP_LOGD("invalid reflectance_pc %u\n",
			(uint32_t)pcal_offset->reflectance_pc);
		return status;
	}

	if ((pcal_offset->rate_fractional_bits[ptiming->cal_select] < 12U) ||
			(pcal_offset->rate_fractional_bits[ptiming->cal_select] > 20U)) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CAL_PARM,
			(uint8_t)1U);
		VL53LB_HAP_LOGD("invalid rate_fractional_bits %u\n",
			(uint32_t)pcal_offset->rate_fractional_bits[
				ptiming->cal_select]);
		return status;
	}

	pcal_dss = &(pdevice->cal.cal_dss);

	if (pcal_dss->dss_max_light_effective_spads < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CHECK_INPUT,
			(uint8_t)VL53LB_TD_INVALID_DEVICE_CAL_PARM,
			(uint8_t)2U);
		VL53LB_HAP_LOGD("invalid dss_max_light_effective_spads %u\n",
			(uint32_t)pcal_dss->dss_max_light_effective_spads);
		return status;
	}

	return status;
}

void vl53lb_td_calc_timing(
	const struct  vl53lb_hap_device_cfg    *pdevice_cfg,
	struct  vl53lb_td_timing_t       *ptiming)
{

	const struct vl53lb_hap_vcsel_timing  *ptiming_cfg =
		&(pdevice_cfg->vcsel_timing);

	ptiming->effective_bins_per_pclk =
		(uint32_t)(8U >> ptiming_cfg->histo_bin_width);

	ptiming->tactive_pclks = (uint32_t)(ptiming_cfg->tactive + 1U);
	ptiming->tactive_pclks <<= ptiming_cfg->histo_bin_width;

	ptiming->hist_no_of_bins =
		ptiming->tactive_pclks * ptiming->effective_bins_per_pclk;
	ptiming->vcsel_pulse_width_bins =
		(uint32_t)(ptiming_cfg->pulse_width + 1U);

	ptiming->vcsel_timing__ranging_window =
		(uint32_t)ptiming_cfg->ambient_window <<
		(uint32_t)ptiming_cfg->ranging_window_multiple;

	ptiming->macro_period_vclks = ptiming_cfg->tamb_deadtime;
	ptiming->macro_period_vclks += ptiming_cfg->ambient_window;
	ptiming->macro_period_vclks += ptiming->vcsel_timing__ranging_window;

	ptiming->macro_period_duty_cycle =
		(ptiming->vcsel_timing__ranging_window << 12U);
	ptiming->macro_period_duty_cycle += (ptiming->macro_period_vclks >> 1U);
	ptiming->macro_period_duty_cycle /= ptiming->macro_period_vclks;
}

void vl53lb_td_calc_bin_width_mm(
	const struct  vl53lb_hap_device_cfg     *pdevice_cfg,
	struct  vl53lb_td_timing_t        *ptiming)
{

	ptiming->pll_period_us =
		(uint32_t)(((uint64_t)1U << 30U) /
		pdevice_cfg->pll_freq.req_pll_freq_mhz);

	ptiming->bin_width_us =
		ptiming->pll_period_us / ptiming->effective_bins_per_pclk;

	ptiming->bin_width_mm =
		vl53lb_maths_mult_32x32_32(
			VL53LB_DEF__TD_DISTANCE_MM_PER_US_AIR,
			ptiming->bin_width_us,
			15U);
}

int32_t vl53lb_td_calc_wrap_distance(
	const struct  vl53lb_td_cfg_t      *palgo_cfg,
	const struct  vl53lb_td_timing_t   *ptiming,
	struct  vl53lb_td_distance_t *pdistance)
{

	int32_t status = VL53LB_TD_NO_ERROR;

	pdistance->wrap_around_phase = ptiming->hist_no_of_bins << 4U;
	if (pdistance->wrap_around_phase > palgo_cfg->td_max_zero_phase) {
		pdistance->wrap_around_phase -= palgo_cfg->td_max_zero_phase;
		VL53LB_HAP_LOGD("wrap_around_phase exceeded max zero phase\n");
	} else {
		pdistance->wrap_around_phase = 0U;

		status = VL53LB_TD_INVALID_ALGO_INPUT_PARM;

		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_WRAP_DISTANCE,
			(uint8_t)status,
			(uint8_t)0);
			VL53LB_HAP_LOGD("wrap_around_phase within max zero phase\n");
		return status;
	}

	pdistance->wrap_around_distance_mm =
			(pdistance->wrap_around_phase * ptiming->bin_width_mm);
	pdistance->wrap_around_distance_mm += ((uint32_t)1U << 10U);
	pdistance->wrap_around_distance_mm >>= 11U;

	return status;
}

void vl53lb_td_calc_cal_rate_scaler(
	struct  vl53lb_hap_calibration_offset  *pcal_off,
	struct  vl53lb_td_cfg_t                *palgo_cfg,
	struct  vl53lb_td_distance_t           *pdistance,
	struct  vl53lb_td_int_t                *pint)
{

	uint32_t  rate_dist_ratio    = 0U;
	uint32_t  rate_dist_ratio_sq = 0U;
	uint32_t  rate_reflect_ratio = 0U;
	uint32_t  rate_scaler        = 0U;

	rate_dist_ratio =
		vl53lb_maths_div_32x32_32(
			(uint32_t)pcal_off->distance_mm,
			pdistance->wrap_around_distance_mm,
			24U);

	rate_dist_ratio_sq =
		vl53lb_maths_mult_32x32_32(
			rate_dist_ratio,
			rate_dist_ratio,
			16U);

	rate_reflect_ratio =
		vl53lb_maths_div_32x32_32(
			palgo_cfg->td_wrap_reflectance_pc,
			pcal_off->reflectance_pc,
			22U);

	rate_scaler =
		vl53lb_maths_mult_32x32_32(
			rate_dist_ratio_sq,
			rate_reflect_ratio,
			25U);

	pint->cal_rate_dist_ratio    = rate_dist_ratio;
	pint->cal_rate_dist_ratio_sq = rate_dist_ratio_sq;
	pint->cal_rate_reflect_ratio = rate_reflect_ratio;
	pint->cal_rate_scaler = rate_scaler;
}

int32_t vl53lb_td_calc_sig_events_scaler(
	uint32_t                        dss_max_light_effective_spads,
	struct  vl53lb_hap_device_cfg  *pdevice_cfg,
	struct  vl53lb_td_cfg_t        *palgo_cfg,
 	struct  vl53lb_td_timing_t     *ptiming,
	struct  vl53lb_td_ffp_t        *pffp,
	struct  vl53lb_td_int_t        *pint)
{

	int32_t status = VL53LB_TD_NO_ERROR;
	vl53lb_maths_ffp_set_u32(
		pint->cal_rate_scaler,
		25U,
		&(pffp->tmp0));

	vl53lb_maths_ffp_set_u32(
		palgo_cfg->td_amb_correction_factor,
		12U,
		&(pffp->tmp1));

	status = vl53lb_maths_ffp_mult_u32(
		&(pffp->tmp0),
		&(pffp->tmp1),
		&(pint->sig_events_scaler));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)0);
		VL53LB_HAP_LOGD(
			"maths::mult:: failed, value1: %u,%u value2: %u,%u\n",
			pffp->tmp0.u32_value, pffp->tmp0.frac_bits,
			pffp->tmp1.u32_value, pffp->tmp1.frac_bits);
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		ptiming->macro_period_duty_cycle,
		12U,
		&(pffp->tmp0));

	status = vl53lb_maths_ffp_mult_u32(
		&(pffp->tmp0),
		&(pint->sig_events_scaler),
		&(pint->sig_events_scaler));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)1);
		VL53LB_HAP_LOGD(
			"maths::mult:: failed, value1: %u,%u value2: %u,%u\n",
			pffp->tmp0.u32_value, pffp->tmp0.frac_bits,
			pffp->tmp1.u32_value, pffp->tmp1.frac_bits);
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		dss_max_light_effective_spads,
		8U,
		&(pffp->tmp0));

	status = vl53lb_maths_ffp_mult_u32(
		&(pffp->tmp0),
		&(pint->sig_events_scaler),
		&(pint->sig_events_scaler));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)2);
		VL53LB_HAP_LOGD(
			"maths::mult:: failed, value1: %u,%u value2: %u,%u\n",
			pffp->tmp0.u32_value, pffp->tmp0.frac_bits,
			pffp->tmp1.u32_value, pffp->tmp1.frac_bits);
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		pdevice_cfg->timing.req_tint,
		0U,
		&(pffp->tmp0));

	status = vl53lb_maths_ffp_mult_u32(
		&(pffp->tmp0),
		&(pint->sig_events_scaler),
		&(pint->sig_events_scaler));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)3);
		VL53LB_HAP_LOGD(
			"maths::mult:: failed, value1: %u,%u value2: %u,%u\n",
			pffp->tmp0.u32_value, pffp->tmp0.frac_bits,
			pffp->tmp1.u32_value, pffp->tmp1.frac_bits);
		return status;
	}

	return status;
}

int32_t vl53lb_td_set_cal_rate(
	uint32_t                                timing__cal_select,
	struct  vl53lb_hap_calibration_offset  *pcal,
	struct  vl53lb_td_int_t                *pint)
{
	int32_t status = VL53LB_TD_NO_ERROR;

	if (timing__cal_select > 2U) {
		VL53LB_HAP_LOGD("Invalid parm value: %u\n",
			(uint32_t)timing__cal_select);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__SET_CAL_RATE,
			(uint8_t)VL53LB_HAP_INVALID_TUNING,
			(uint8_t)0U);
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		pcal->rate_mcps_per_spad[timing__cal_select],
		pcal->rate_fractional_bits[timing__cal_select],
		&(pint->cal_rate_mcps_per_spad));

	return status;
}

int32_t vl53lb_td_calc_sig_events(
	struct  vl53lb_td_int_t          *pint,
	struct  vl53lb_td_events_t       *pevents)
{
	int32_t status = VL53LB_TD_NO_ERROR;

	status =
		vl53lb_maths_ffp_mult_u32(
			&(pint->cal_rate_mcps_per_spad),
			&(pint->sig_events_scaler),
			&(pevents->sig_events));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_SIG_EVENTS_1M,
			(uint8_t)status,
			(uint8_t)0U);
		VL53LB_HAP_LOGD(
			"maths::mult: failed, value1: %u,%u value2: %u,%u\n",
			pint->cal_rate_mcps_per_spad.u32_value,
			pint->cal_rate_mcps_per_spad.frac_bits,
			pint->sig_events_scaler.u32_value,
			pint->sig_events_scaler.frac_bits);
		return status;
	}

	vl53lb_maths_ffp_sqrt_u32(
		&(pevents->sig_events),
		&(pevents->sig_noise));

	return status;
}

int32_t vl53lb_td_calc_tdither_max(
	const struct  vl53lb_hap_device_cfg   *pdevice_cfg,
	struct  vl53lb_td_cfg_t         *palgo_cfg,
	const struct  vl53lb_td_timing_t      *ptiming,
	struct  vl53lb_td_events_t      *pevents,
	struct  vl53lb_td_ffp_t         *pffp_tmp,
	struct  vl53lb_td_tmp_t         *ptd_tmp,
	struct  vl53lb_td_op_t          *pop)
{

	int32_t  status = VL53LB_TD_NO_ERROR;
	uint32_t tmp32u0      = 0U;
	uint32_t tmp32u1      = 0U;
	uint32_t frac_bits    = 0U;

	vl53lb_maths_ffp_set_u32(
		palgo_cfg->td_noise_sigma_multiplier,
		4U,
		&(pffp_tmp->tmp0));

	status =
		vl53lb_maths_ffp_mult_u32(
			&(pffp_tmp->tmp0),
			&(pevents->sig_noise),
			&(pffp_tmp->tmp1));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_TDITHER_MAX,
			(uint8_t)status,
			(uint8_t)0U);
		VL53LB_HAP_LOGD(
			"maths::mult:: failed, value1: %u,%u value2: %u,%u\n",
			pffp_tmp->tmp0.u32_value,
			pffp_tmp->tmp0.frac_bits,
			pevents->sig_noise.u32_value,
			pevents->sig_noise.frac_bits);
		return status;
	}

	status =
		vl53lb_maths_ffp_add_u32(
			&(pevents->sig_events),
			&(pffp_tmp->tmp1),
			&(ptd_tmp->dither_tmp0));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_TDITHER_MAX,
			(uint8_t)status,
			(uint8_t)1U);
		VL53LB_HAP_LOGD(
			"maths::add:: failed, value1: %u,%u value2: %u,%u\n",
			pevents->sig_events.u32_value,
			pevents->sig_events.frac_bits,
			pffp_tmp->tmp1.u32_value,
			pffp_tmp->tmp1.frac_bits);
		return status;

	}

	tmp32u0  = (uint32_t)pdevice_cfg->hist_pipe_cfg.corr_snr_thresh;
	tmp32u0 *= palgo_cfg->td_snr_safety_margin_factor;
	tmp32u0 >>= 8U;
	tmp32u1 = tmp32u0 * tmp32u0;

	vl53lb_maths_ffp_set_u32(
		tmp32u1,
		16U,
		&(ptd_tmp->dither_tmp1));

	status =
		vl53lb_maths_ffp_div_u32(
			&(ptd_tmp->dither_tmp0),
			&(ptd_tmp->dither_tmp1),
			&(ptd_tmp->dither_tmp2));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_TDITHER_MAX,
			(uint8_t)status,
			(uint8_t)2U);
		VL53LB_HAP_LOGD(
			"maths::div:: failed, value1: %u,%u value2: %u,%u\n",
			ptd_tmp->dither_tmp0.u32_value,
			ptd_tmp->dither_tmp0.frac_bits,
			ptd_tmp->dither_tmp1.u32_value,
			ptd_tmp->dither_tmp1.frac_bits);
		return status;
	}

	tmp32u0  = ptiming->effective_bins_per_pclk << 1U;
	tmp32u0 *= ptiming->vcsel_pulse_width_bins;

	vl53lb_maths_ffp_set_u32(
		tmp32u0,
		0U,
		&(pffp_tmp->tmp0));

	status =
		vl53lb_maths_ffp_mult_u32(
			&(pffp_tmp->tmp0),
			&(ptd_tmp->dither_tmp2),
			&(ptd_tmp->dither_tmp3));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_TDITHER_MAX,
			(uint8_t)status,
			(uint8_t)3U);
		VL53LB_HAP_LOGD(
			"maths::mult:: failed, value1: %u,%u value2: %u,%u\n",
			pffp_tmp->tmp0.u32_value,
			pffp_tmp->tmp0.frac_bits,
			ptd_tmp->dither_tmp2.u32_value,
			ptd_tmp->dither_tmp2.frac_bits);
		return status;
	}

	tmp32u0  = ptiming->hist_no_of_bins * ptiming->hist_no_of_bins;

	vl53lb_maths_ffp_set_u32(
		tmp32u0,
		0U,
		&(pffp_tmp->tmp0));

	status =
		vl53lb_maths_ffp_add_u32(
			&(pffp_tmp->tmp0),
			&(ptd_tmp->dither_tmp3),
			&(pffp_tmp->tmp1));
	if (status != VL53LB_TD_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_TIMING_DITHER_ID,
			(uint8_t)VL53LB_TD_FUNC_ID__CALC_TDITHER_MAX,
			(uint8_t)status,
			(uint8_t)4U);
		VL53LB_HAP_LOGD(
			"maths::add:: failed, value1: %u,%u value2: %u,%u\n",
			pffp_tmp->tmp0.u32_value,
			pffp_tmp->tmp0.frac_bits,
			ptd_tmp->dither_tmp3.u32_value,
			ptd_tmp->dither_tmp3.frac_bits);
		return status;
	}

	vl53lb_maths_ffp_sqrt_u32(
		&(pffp_tmp->tmp1),
		&(ptd_tmp->dither_tmp4));

	frac_bits = ptd_tmp->dither_tmp4.frac_bits;

	tmp32u0 = ptiming->hist_no_of_bins << frac_bits;

	if (tmp32u0 < ptd_tmp->dither_tmp4.u32_value) {
		tmp32u0 = ptd_tmp->dither_tmp4.u32_value - tmp32u0;
		VL53LB_HAP_LOGD(
			"dither_tmp4: %u > hist_no_of_bins: %u\n",
			(uint32_t)ptd_tmp->dither_tmp4.u32_value,
			(uint32_t)tmp32u0);
	} else {
		tmp32u0 = 0U;
		VL53LB_HAP_LOGD(
			"dither_tmp4: %u <= hist_no_of_bins: %u\n",
			(uint32_t)ptd_tmp->dither_tmp4.u32_value,
			(uint32_t)tmp32u0);
	}

	tmp32u0 <<= 5U;
	tmp32u0 += (ptiming->effective_bins_per_pclk >> 1U);
	tmp32u0 /= ptiming->effective_bins_per_pclk;

	vl53lb_maths_ffp_set_u32(
		tmp32u0,
		frac_bits + 5U,
		&(ptd_tmp->dither_tmp5));

	pop->no_of_dither_steps =
		vl53lb_maths_ffp_get_u32(
			&(ptd_tmp->dither_tmp5),
			0U);

	pop->vcsel_timing__tdither_max = 0U;
	if (pop->no_of_dither_steps > 0U) {
		pop->vcsel_timing__tdither_max = pop->no_of_dither_steps - 1U;
		VL53LB_HAP_LOGD(
			"no_of_dither_steps: %u, vcsel_timing__tdither_max: %u\n",
			(uint32_t)pop->no_of_dither_steps,
			(uint32_t)pop->vcsel_timing__tdither_max);
	}

	pop->tdither_max_clipped_flag  = 0U;
	if (pop->vcsel_timing__tdither_max > VL53LB_DEF__TDITHER_MAX__MAX) {
		pop->vcsel_timing__tdither_max = VL53LB_DEF__TDITHER_MAX__MAX;
		pop->tdither_max_clipped_flag = 1U;
	}

	return status;
}

void vl53lb_td_calc_vcsel_shot_avg(
	const struct  vl53lb_td_timing_t      *ptiming,
	struct  vl53lb_td_op_t          *pop)
{

	pop->vcsel_shot_avg_period_pclks =
		(ptiming->tactive_pclks << 1U) + pop->vcsel_timing__tdither_max;

	pop->vcsel_shot_avg_period_us =
		VL53LB_MUL_32X32_32(
			pop->vcsel_shot_avg_period_pclks,
			ptiming->pll_period_us,
			1U);
}
