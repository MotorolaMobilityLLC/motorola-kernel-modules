/*******************************************************************************
* @file    vl53lb_med_dmax_internal.c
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

#include "vl53lb_maths.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_med_dmax_errors.h"
#include "vl53lb_med_dmax_defs.h"
#include "vl53lb_med_dmax_luts.h"
#include "vl53lb_med_dmax_internal.h"
#include "vl53lb_hap_platform_log.h"

uint32_t vl53lb_dmax_align_frac_bits(
	uint32_t    ip_value,
	uint32_t    ip_frac_bits,
	uint32_t    op_frac_bits)
{

	uint32_t  op_value  = 0U;
	uint32_t  bit_shift = 0U;

	if (op_frac_bits > ip_frac_bits) {
		bit_shift = op_frac_bits - ip_frac_bits;
		op_value = ip_value << bit_shift;
	} else {
		bit_shift = ip_frac_bits - op_frac_bits;
		op_value = ip_value >> bit_shift;
	}

	return op_value;
}

int32_t vl53lb_dmax_calc_dss_effective_spad_count(
	const struct  vl53lb_hap_device_cfg             *pdevice_cfg,
	const struct  vl53lb_hap_calibration_dss        *pcal,
	const struct  vl53lb_med_dmax_cfg               *palgo_cfg,
	const struct  vl53lb_med_dmax_ip                *pip,
	const struct  vl53lb_med_dmax_amb_rate          *pamb,
	struct  vl53lb_med_dmax_dss_int           *pint,
	struct  vl53lb_med_dmax_dss_op            *pop)
{

	int32_t  status = VL53LB_MED_DMAX_NO_ERROR;
	uint64_t tmp64u = 0U;
	uint32_t  error = 0U;

	if (pip->target_reflectance_pc > 0U) {
		pint->amb_reflectance_ratio =
			palgo_cfg->dmax_amb_op_reflectance_pc << (4U + 12U);
		pint->amb_reflectance_ratio /= pip->target_reflectance_pc;
	} else {
		pint->amb_reflectance_ratio = 4096U;
		VL53LB_HAP_LOGD(
			"Invalid target reflectance %u\n",
			pip->target_reflectance_pc);
	}

	pint->aligned_amb_mcps_per_spad =
		vl53lb_dmax_align_frac_bits(
			pamb->amb_rate_mcps_per_spad.u32_value,
			pamb->amb_rate_mcps_per_spad.frac_bits,
			20U);

	pint->aligned_dcr_mcps_per_spad =
		vl53lb_dmax_align_frac_bits(
			pip->dcr_mcps_per_spad,
			pip->dcr_rate_fractional_bits,
			20U);

	tmp64u = VL53LB_MUL_32X32_64(pint->aligned_amb_mcps_per_spad,
				     pint->amb_reflectance_ratio);
	pint->scaled_amb_mcps_per_spad = (uint32_t)(tmp64u >> 12U);

	switch (palgo_cfg->dmax_amb_mode_sel) {
	case VL53LB_DMAX_AMB_MODE_SEL__FMT_DARK:
		pint->total_mcps_per_spad = pint->aligned_dcr_mcps_per_spad;
		break;
	case VL53LB_DMAX_AMB_MODE_SEL__FMT_AMBIENT:
		pint->total_mcps_per_spad = pint->scaled_amb_mcps_per_spad;
		pint->total_mcps_per_spad += pint->aligned_dcr_mcps_per_spad;
		break;
	case VL53LB_DMAX_AMB_MODE_SEL__HOST:
		pint->total_mcps_per_spad = pint->aligned_amb_mcps_per_spad;
		break;
	default:

		pint->total_mcps_per_spad = pint->scaled_amb_mcps_per_spad;
		pint->total_mcps_per_spad += pint->aligned_dcr_mcps_per_spad;
		break;
	}

	pint->total_mcps_per_spad >>= 4U;

	pint->dss_tgt_rate_mcps_per_mpx =
		pdevice_cfg->dss.tgt_rate_upper_thresh_mcps;
	pint->dss_tgt_rate_mcps_per_mpx +=
		pdevice_cfg->dss.tgt_rate_lower_thresh_mcps;
	pint->dss_tgt_rate_mcps_per_mpx >>= 1U;

	if (pint->total_mcps_per_spad > 0U) {
		pint->dss_req_effective_spad_per_mpx =
			pint->dss_tgt_rate_mcps_per_mpx << 20U;
		pint->dss_req_effective_spad_per_mpx /=
			pint->total_mcps_per_spad;
	} else {
		pint->dss_req_effective_spad_per_mpx =
			pdevice_cfg->dss.max_spads_mpx;
		VL53LB_HAP_LOGD(
			"Invalid total rate %u\n",
			pint->total_mcps_per_spad);
	}

	if (pint->dss_req_effective_spad_per_mpx <
	    pdevice_cfg->dss.min_spads_mpx) {
		pint->dss_req_effective_spad_per_mpx =
				pdevice_cfg->dss.min_spads_mpx;
		VL53LB_HAP_LOGD(
			"Invalid req spads %u < min %u\n",
			pint->dss_req_effective_spad_per_mpx,
			pdevice_cfg->dss.min_spads_mpx);
	}

	if (pint->dss_req_effective_spad_per_mpx >
	    pdevice_cfg->dss.max_spads_mpx) {
		pint->dss_req_effective_spad_per_mpx =
				pdevice_cfg->dss.max_spads_mpx;
		VL53LB_HAP_LOGD(
			"Invalid req spads %u > max %u\n",
			pint->dss_req_effective_spad_per_mpx,
			pdevice_cfg->dss.max_spads_mpx);
	}

	pint->dss_spad_count_per_mpx_1x =
		pint->dss_req_effective_spad_per_mpx;
	pint->dss_spad_count_per_mpx_1x >>=
		VL53LB_DEF__DSS__EFFECTIVE_SPAD_COUNT__FRAC_BITS;

	pint->dss_spad_count_per_mpx_1x_frac =
		pint->dss_req_effective_spad_per_mpx;
	pint->dss_spad_count_per_mpx_1x_frac -=
		(pint->dss_spad_count_per_mpx_1x <<
			VL53LB_DEF__DSS__EFFECTIVE_SPAD_COUNT__FRAC_BITS);

	pint->dss_spad_count_per_mpx_5x = pint->dss_spad_count_per_mpx_1x_frac;
	pint->dss_spad_count_per_mpx_5x +=
		(uint32_t)(pcal->spad__aperture_rtn >> 1U);
	if (pcal->spad__aperture_rtn > 0U) {
		pint->dss_spad_count_per_mpx_5x /= pcal->spad__aperture_rtn;
		VL53LB_HAP_LOGD(
			"spad__aperture_rtn %u\n",
			pcal->spad__aperture_rtn);
	} else {
		VL53LB_HAP_LOGD(
			"Invalid spad__aperture_rtn %u\n",
			pcal->spad__aperture_rtn);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__DSS_EFFECTIVE_SPAD,
			(uint8_t)VL53LB_MED_DMAX_INVALID_APERTURE_RTN,
			(uint8_t)error);
		return status;
	}

	if (pint->dss_spad_count_per_mpx_1x >
			VL53LB_DEF__DSS__1X_MAX_SPAD_COUNT_PER_MPX) {
		pint->dss_spad_count_per_mpx_1x =
				VL53LB_DEF__DSS__1X_MAX_SPAD_COUNT_PER_MPX;
		VL53LB_HAP_LOGD(
			"Invalid 1x spads %u > max %u\n",
			pint->dss_spad_count_per_mpx_1x,
			VL53LB_DEF__DSS__1X_MAX_SPAD_COUNT_PER_MPX);
	}

	if (pint->dss_spad_count_per_mpx_5x >
			VL53LB_DEF__DSS__5X_MAX_SPAD_COUNT_PER_MPX) {
		pint->dss_spad_count_per_mpx_5x =
			VL53LB_DEF__DSS__5X_MAX_SPAD_COUNT_PER_MPX;
		VL53LB_HAP_LOGD(
			"Invalid 5x spads %u > max %u\n",
			pint->dss_spad_count_per_mpx_5x,
			VL53LB_DEF__DSS__5X_MAX_SPAD_COUNT_PER_MPX);
	}

	pint->dss_spad_count_per_mpx = pint->dss_spad_count_per_mpx_1x;
	pint->dss_spad_count_per_mpx += pint->dss_spad_count_per_mpx_5x;

	pint->dss_effective_spad_per_mpx = pint->dss_spad_count_per_mpx_1x <<
			VL53LB_DEF__DSS__EFFECTIVE_SPAD_COUNT__FRAC_BITS;

	pint->dss_effective_spad_per_mpx +=
		(pint->dss_spad_count_per_mpx_5x * pcal->spad__aperture_rtn);

	pop->dss_spad_count =
		pint->dss_spad_count_per_mpx * VL53LB_DEF__DSS__MPX_COUNT;
	pop->dss_effective_spad_count =
		pint->dss_effective_spad_per_mpx * VL53LB_DEF__DSS__MPX_COUNT;

	if (pop->dss_spad_count > pcal->dss_max_dark_effective_spads) {
		pop->dss_spad_count = pcal->dss_max_dark_effective_spads;
		VL53LB_HAP_LOGD(
			"Invalid dark spads %u > max %u\n",
			pop->dss_spad_count,
			pcal->dss_max_dark_effective_spads);
	}

	if (pop->dss_effective_spad_count >
	    pcal->dss_max_light_effective_spads) {
		pop->dss_effective_spad_count =
			pcal->dss_max_light_effective_spads;
		VL53LB_HAP_LOGD(
			"Invalid light spads %u > max %u\n",
			pop->dss_effective_spad_count,
			pcal->dss_max_light_effective_spads);
	}

	return status;
}

void vl53lb_dmax_calc_wrap_dmax_mm(
	const struct  vl53lb_hap_device_cfg          *pdevice_cfg,
	const struct  vl53lb_hap_device_results      *presults,
	const struct  vl53lb_med_dmax_cfg            *palgo_cfg,
	struct  vl53lb_med_dmax_wrap_int       *pint,
	struct  vl53lb_med_dmax_op             *pop)
{

	uint32_t  tmp32u = 0U;

	pint->hist_no_of_bins =
		(uint32_t)((pdevice_cfg->vcsel_timing.tactive + 1U) << 3U);

	pint->wrap_dmax_phase = pint->hist_no_of_bins << 4U;

	tmp32u = (uint32_t)palgo_cfg->dmax_wrap__max_zero_phase;
	tmp32u += (uint32_t)palgo_cfg->dmax_wrap__max_phase_margin;

	if (pint->wrap_dmax_phase > tmp32u) {
		pint->wrap_dmax_phase -= tmp32u;

		pop->wrap_dmax_mm = pint->wrap_dmax_phase;
		pop->wrap_dmax_mm *=
			(uint32_t) presults->hist_meta.bin_width_mm;
		pop->wrap_dmax_mm >>= (4U + 9U);
	} else {
		pint->wrap_dmax_phase = 0U;
		pop->wrap_dmax_mm = 0U;
	}

	if (pop->wrap_dmax_mm > VL53LB_DEF__WRAP_DMAX_MM__MAX) {
		pop->wrap_dmax_mm = VL53LB_DEF__WRAP_DMAX_MM__MAX;
		VL53LB_HAP_LOGD(
			"Invalid wrap_dmax_mm %u > max %u\n",
			pop->wrap_dmax_mm,
			VL53LB_DEF__WRAP_DMAX_MM__MAX);
	}
}

int32_t vl53lb_dmax_calc_amb_rate_mcps_per_spad(
	struct  vl53lb_hap_device_results  *presults,
	const struct  vl53lb_med_dmax_cfg        *pcfg,
	struct  vl53lb_med_dmax_ffp        *pffp,
	struct  vl53lb_med_dmax_amb_rate   *prate)
{
	int32_t  status = VL53LB_MED_DMAX_NO_ERROR;

	if (pcfg->dmax_amb_source_sel == VL53LB_DMAX_AMB_SOURCE_SEL__EVENTS) {

		vl53lb_maths_ffp_set_u32(
				presults->rtn_hist.events.hist__amb_window_events,
				0U,
				&(pffp->tmp0));

		vl53lb_maths_ffp_set_u32(
				presults->hist_meta.amb_duration_us,
				5U,
				&(pffp->tmp1));

		status =
			vl53lb_maths_ffp_div_u32(
				&(pffp->tmp0),
				&(pffp->tmp1),
				&(prate->amb_rate_mcps));
		if (status < VL53LB_MED_DMAX_NO_ERROR) {
			status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__CALC_AMB_RATE,
			(uint8_t)status,
			(uint8_t)0);
			return status;
		}

		vl53lb_maths_ffp_set_u32(
			(uint32_t)presults->rtn_hist.channel.hist__effective_spad_count,
			8U,
			&(pffp->tmp2));

		status =
			vl53lb_maths_ffp_div_u32(
				&(prate->amb_rate_mcps),
				&(pffp->tmp2),
				&(prate->amb_rate_mcps_per_spad));
		if (status < VL53LB_MED_DMAX_NO_ERROR) {
			status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__CALC_AMB_RATE,
			(uint8_t)status,
			(uint8_t)1);
			return status;
		}

	} else {

		vl53lb_maths_ffp_set_u32(
				0U,
				0U,
				&(prate->amb_rate_mcps));

		vl53lb_maths_ffp_set_u32(
				presults->rtn_channel.amb_rate_mcps_per_spad,
				presults->rng_common.rate_fractional_bits,
				&(prate->amb_rate_mcps_per_spad));

	}

	return status;
}

void vl53lb_dmax_calc_cal_rate_scaler(
	struct  vl53lb_hap_calibration_offset *pcal,
	struct  vl53lb_med_dmax_cfg           *pcfg,
	struct  vl53lb_med_dmax_amb_int       *pint)
{

	uint32_t  cal_rate_dist_ratio    = 0U;
	uint32_t  cal_rate_dist_ratio_sq = 0U;
	uint32_t  cal_rate_reflect_ratio = 0U;
	uint32_t  cal_rate_scaler        = 0U;

	uint64_t  tmp64u0 = 0U;

	cal_rate_dist_ratio = (uint32_t)pcal->distance_mm << 20U;

	if (cal_rate_dist_ratio > 0) {
		cal_rate_dist_ratio /= 1000U;
		VL53LB_HAP_LOGD(
			"Valid cal_offset.distance_mm %u\n",
			pcal->distance_mm);
	}

	tmp64u0 = VL53LB_MUL_32X32_64(cal_rate_dist_ratio, cal_rate_dist_ratio);
	cal_rate_dist_ratio_sq = (uint32_t)(tmp64u0 >> 12U);

	cal_rate_reflect_ratio = pcfg->dmax_amb_op_reflectance_pc << 24U;

	if (pcal->reflectance_pc > 0U) {
		cal_rate_reflect_ratio /= pcal->reflectance_pc;
		VL53LB_HAP_LOGD(
			"Valid cal_offset.reflectance_pc %u\n",
			pcal->reflectance_pc);
	}

	tmp64u0 = VL53LB_MUL_32X32_64(cal_rate_dist_ratio_sq,
				      cal_rate_reflect_ratio);
	cal_rate_scaler = (uint32_t)(tmp64u0 >> 25U);

	pint->cal_rate_dist_ratio_sq = cal_rate_dist_ratio_sq;
	pint->cal_rate_reflect_ratio = cal_rate_reflect_ratio;
	pint->cal_rate_scaler = cal_rate_scaler;
}

int32_t vl53lb_dmax_calc_sig_events_scaler(
	struct  vl53lb_hap_device_results     *presults,
	struct  vl53lb_med_dmax_ffp           *pffp,
	struct  vl53lb_med_dmax_dss_op        *pdss,
	struct  vl53lb_med_dmax_amb_int       *pint)
{

	int32_t status = VL53LB_MED_DMAX_NO_ERROR;

	vl53lb_maths_ffp_set_u32(
		pint->cal_rate_scaler,
		27U,
		&(pffp->tmp0));

	vl53lb_maths_ffp_set_u32(
			pdss->dss_effective_spad_count,
			8U,
			&(pffp->tmp1));

	status = vl53lb_maths_ffp_mult_u32(
			&(pffp->tmp0),
			&(pffp->tmp1),
			&(pint->sig_rate_scaler));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__SIG_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)0);
		return status;
	}

	vl53lb_maths_ffp_set_u32(
		presults->hist_meta.pk_duration_us,
		5U,
		&(pffp->tmp2));

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->sig_rate_scaler),
			&(pffp->tmp2),
			&(pint->sig_events_scaler));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__SIG_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)1);
		return status;
	}

	return status;
}

int32_t vl53lb_dmax_calc_sig_events_1m(
	struct  vl53lb_med_dmax_amb_int      *pint,
	struct  vl53lb_med_dmax_events       *pevents)
{

	int32_t status = vl53lb_maths_ffp_mult_u32(
				&(pint->cal_rate_mcps_per_spad),
				&(pint->sig_events_scaler),
				&(pevents->sig_events_1m));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__SIG_EVENTS_1M,
				(uint8_t)status,
				0U);
	}

	return status;
}

int32_t vl53lb_dmax_calc_amb_events_scaler(
	struct  vl53lb_hap_device_results    *presults,
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_ip           *pip,
	struct  vl53lb_med_dmax_dss_op       *pdss,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_amb_int      *pint)
{
	int32_t  status = VL53LB_MED_DMAX_NO_ERROR;

	switch (pcfg->dmax_amb_mode_sel) {
	case VL53LB_DMAX_AMB_MODE_SEL__FMT_AMBIENT:
	case VL53LB_DMAX_AMB_MODE_SEL__SYSTEM_MODEL:
		vl53lb_maths_ffp_set_u32(
			(pdss->dss_effective_spad_count *
				pcfg->dmax_amb_op_reflectance_pc),
			8U,
			&(pffp->tmp0));

		vl53lb_maths_ffp_set_u32(
			pip->target_reflectance_pc,
			4U,
			&(pffp->tmp1));

		status = vl53lb_maths_ffp_div_u32(
				&(pffp->tmp0),
				&(pffp->tmp1),
				&(pint->amb_rate_scaler));
		if (status < VL53LB_MED_DMAX_NO_ERROR) {
			status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_EVENTS_SCALER,
				(uint8_t)status,
				(uint8_t)0);
			return status;
		}
		break;
	case VL53LB_DMAX_AMB_MODE_SEL__HOST:
		vl53lb_maths_ffp_set_u32(
			pdss->dss_effective_spad_count,
			8U,
			&(pint->amb_rate_scaler));
		break;
	default:
		vl53lb_maths_ffp_set_u32(
			0U,
			0U,
			&(pint->amb_rate_scaler));
		break;
	}

	vl53lb_maths_ffp_set_u32(
		presults->hist_meta.pk_duration_us,
		5U,
		&(pffp->tmp3));

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->amb_rate_scaler),
			&(pffp->tmp3),
			&(pint->amb_events_scaler));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_MEDIAN_DMAX_ID,
			(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_EVENTS_SCALER,
			(uint8_t)status,
			(uint8_t)1);
		return status;
	}

	return status;
}

int32_t vl53lb_dmax_calc_amb_events(
	struct  vl53lb_med_dmax_amb_rate     *prate,
	struct  vl53lb_med_dmax_amb_int      *pint,
	const struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_events       *pevents)
{
	int32_t  status = VL53LB_MED_DMAX_NO_ERROR;

	(void)pffp;

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->amb_events_scaler),
			&(prate->amb_rate_mcps_per_spad),
			&(pevents->amb_events));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_EVENTS,
				(uint8_t)status,
				(uint8_t)0);
	}

	return status;
}

int32_t vl53lb_dmax_calc_dcr_events_scaler(
	struct  vl53lb_hap_device_results    *presults,
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_dss_op       *pdss,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_amb_int      *pint)
{
	int32_t  status = VL53LB_MED_DMAX_NO_ERROR;

	switch (pcfg->dmax_amb_mode_sel) {
	case VL53LB_DMAX_AMB_MODE_SEL__FMT_DARK:
	case VL53LB_DMAX_AMB_MODE_SEL__SYSTEM_MODEL:

		vl53lb_maths_ffp_set_u32(
			presults->hist_meta.pk_duration_us,
			5U,
			&(pffp->tmp0));

		vl53lb_maths_ffp_set_u32(
			(uint32_t)pdss->dss_spad_count,
			0U,
			&(pffp->tmp1));

		status = vl53lb_maths_ffp_mult_u32(
				&(pffp->tmp0),
				&(pffp->tmp1),
				&(pffp->tmp2));
		if (status < VL53LB_MED_DMAX_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"Error %d\n", status);
			status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__DCR_EVENTS_SCALER,
				(uint8_t)status,
				(uint8_t)0);
			return status;
		}
		vl53lb_maths_ffp_opt_u32(
			&(pffp->tmp2),
			&(pint->dcr_events_scaler));

		break;
	default:
		vl53lb_maths_ffp_set_u32(
			0U,
			0U,
			&(pint->dcr_events_scaler));
		break;
	}

	return status;
}

int32_t vl53lb_dmax_calc_dcr_events(
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_ip           *pip,
	struct  vl53lb_med_dmax_amb_rate     *prate,
	struct  vl53lb_med_dmax_amb_int      *pint,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_events       *pevents)
{
	int32_t  status = VL53LB_MED_DMAX_NO_ERROR;

	if (pcfg->dmax_amb_mode_sel == VL53LB_DMAX_AMB_MODE_SEL__FMT_DARK)
		vl53lb_maths_ffp_set_u32(
			prate->amb_rate_mcps_per_spad.u32_value,
			prate->amb_rate_mcps_per_spad.frac_bits,
			&(pffp->tmp0));
	else
		vl53lb_maths_ffp_set_u32(
			pip->dcr_mcps_per_spad,
			pip->dcr_rate_fractional_bits,
			&(pffp->tmp0));

	status =
		vl53lb_maths_ffp_mult_u32(
			&(pint->dcr_events_scaler),
			&(pffp->tmp0),
			&(pevents->dcr_events));

	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__DCR_EVENTS,
				(uint8_t)status,
				(uint8_t)0);
	}
	return status;
}

int32_t vl53lb_dmax_calc_amb_dmax_mm(
	struct  vl53lb_hap_device_cfg        *pdevice_cfg,
	struct  vl53lb_med_dmax_cfg          *pcfg,
	struct  vl53lb_med_dmax_events       *pevents,
	struct  vl53lb_med_dmax_ffp          *pffp,
	struct  vl53lb_med_dmax_amb_int      *pint,
	struct  vl53lb_med_dmax_op           *pop)
{

	int32_t status = VL53LB_MED_DMAX_NO_ERROR;

	vl53lb_maths_ffp_set_u32(
		pdevice_cfg->hist_pipe_cfg.corr_snr_thresh,
		4U,
		&(pffp->tmp0));

	status = vl53lb_maths_ffp_mult_u32(
			&(pffp->tmp0),
			&(pffp->tmp0),
			&(pint->dmax_snr_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)1);
		return status;
	}

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->dmax_snr_sq),
			&(pint->dmax_snr_sq),
			&(pint->dmax_snr_sq_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)2);
		return status;
	}

	vl53lb_maths_ffp_set_u32(2U, 0U, &(pffp->tmp1));

	status = vl53lb_maths_ffp_mult_u32(
			&(pffp->tmp1),
			&(pevents->sig_events_1m),
			&(pint->dmax_numerator));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)3);
		return status;
	}

	status = vl53lb_maths_ffp_add_u32(
			&(pevents->amb_events),
			&(pevents->dcr_events),
			&(pint->dmax_demominator_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)0);
		return status;
	}

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->dmax_snr_sq),
			&(pint->dmax_demominator_sq),
			&(pint->dmax_demominator_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)4);
		return status;
	}

	vl53lb_maths_ffp_set_u32(4U, 0U, &(pffp->tmp2));

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->dmax_demominator_sq),
			&(pffp->tmp2),
			&(pint->dmax_demominator_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)5);
		return status;
	}

	status = vl53lb_maths_ffp_add_u32(
			&(pint->dmax_snr_sq_sq),
			&(pint->dmax_demominator_sq),
			&(pint->dmax_demominator_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)0);
		return status;
	}

	vl53lb_maths_ffp_sqrt_u32(
		&(pint->dmax_demominator_sq),
		&(pint->dmax_demominator));

	status = vl53lb_maths_ffp_add_u32(
			&(pint->dmax_snr_sq),
			&(pint->dmax_demominator),
			&(pint->dmax_demominator));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)1);
		return status;
	}

	status = vl53lb_maths_ffp_div_u32(
			&(pint->dmax_numerator),
			&(pint->dmax_demominator),
			&(pint->dmax_amb_dmax_sq));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)0);
		return status;
	}

	vl53lb_maths_ffp_sqrt_u32(
		&(pint->dmax_amb_dmax_sq),
		&(pint->dmax_amb_dmax));

	vl53lb_maths_ffp_set_u32(
		pcfg->dmax_amb_range_scaler,
		0U,
		&(pffp->tmp3));

	status = vl53lb_maths_ffp_mult_u32(
			&(pint->dmax_amb_dmax),
			&(pffp->tmp3),
			&(pop->ffp_amb_dmax_mm));
	if (status < VL53LB_MED_DMAX_NO_ERROR) {
		VL53LB_HAP_LOGD("Error %d\n", status);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_MEDIAN_DMAX_ID,
				(uint8_t)VL53LB_MED_DMAX_FUNC_ID__AMB_DMAX,
				(uint8_t)status,
				(uint8_t)6);
		return status;
	}

	pop->amb_dmax_mm =
		vl53lb_maths_ffp_get_u32(&(pop->ffp_amb_dmax_mm), 0U);

	if (pop->amb_dmax_mm > VL53LB_DEF__AMB_DMAX_MM__MAX) {
		pop->amb_dmax_mm = VL53LB_DEF__AMB_DMAX_MM__MAX;
		VL53LB_HAP_LOGD("Clipping amb_dmax_mm to %u\n",
			pop->amb_dmax_mm);
	}

	return status;
}

void vl53lb_calc_system_dmax(
	struct  vl53lb_med_dmax_op  *palgo_op)
{

	if (palgo_op->amb_dmax_mm > palgo_op->wrap_dmax_mm) {
		palgo_op->system_dmax_mm = palgo_op->wrap_dmax_mm;
		VL53LB_HAP_LOGD("Using wrap_dmax_mm %u\n",
			palgo_op->system_dmax_mm);
	} else {
		palgo_op->system_dmax_mm = palgo_op->amb_dmax_mm;
		VL53LB_HAP_LOGD("Using amb_dmax_mm %u\n",
			palgo_op->system_dmax_mm);
	}
}
