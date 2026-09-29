/*******************************************************************************
* @file    vl53lb_hap_common_init.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_version.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_hap_platform_log.h"

#define VL53LB_PLL_FREQ_Q          6U
#define VL53LB_PLL_FREQ_ROUNDING   (1U << (VL53LB_PLL_FREQ_Q - 1U))
#define VL53LB_PLL_FREQ_DIV_MHZ    (1U << VL53LB_PLL_FREQ_Q)
#define VL53LB_MODE_BUCKET_MHZ     250U
#define VL53LB_MODE_SIZE            5U

int32_t vl53lb_hap_common_get_version(
		struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HAP_COMMON_DATATYPE_ID,
			(uint8_t)VL53LB_HAP_COMMON_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0U);
		return status;
	}

	pversion->major = VL53LB_HAP_COMMON_DATATYPE_MAJOR;
	pversion->minor = VL53LB_HAP_COMMON_DATATYPE_MINOR;
	pversion->build = VL53LB_HAP_COMMON_DATATYPE_BUILD;
	pversion->revision = VL53LB_HAP_COMMON_DATATYPE_REVISION;

	return status;
}

static inline uint32_t vl53lb_hap_get_mpx_spad_count(
	uint32_t      mpx_defect_map,
	uint32_t      mpx_aperture_map)
{

	uint32_t good_map = 0xFFFFU ^ mpx_defect_map;

	uint32_t spad_map = good_map & mpx_aperture_map;

	uint32_t spad_count = 0U;
	uint32_t b = 0U;

	for (b = 0U; b < 16U; b++) {
		if ((spad_map & 0x0001) == 1U) {
			VL53LB_HAP_LOGD("SPAD %d is good\n", spad_map);
			spad_count++;
		}
		spad_map >>= 1U;
	}

	return spad_count;
}

int32_t vl53lb_hap_cal_dss_update(
	struct  vl53lb_hap_calibration_defect_map    *pdefect_map,
	struct  vl53lb_hap_calibration_dss           *pdss)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	uint32_t  i = 0U;
	uint32_t  rtn_1x_good_spad_count = 0U;
	uint32_t  rtn_5x_good_spad_count = 0U;
	uint32_t  tmp32u = 0U;

	if (pdefect_map == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HAP_COMMON_DATATYPE_ID,
			(uint8_t)VL53LB_HAP_COMMON_FUNC_ID__CAL_DSS_UPDATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (pdss == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HAP_COMMON_DATATYPE_ID,
			(uint8_t)VL53LB_HAP_COMMON_FUNC_ID__CAL_DSS_UPDATE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (pdss->spad__aperture_rtn < 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HAP_COMMON_DATATYPE_ID,
			(uint8_t)VL53LB_HAP_COMMON_FUNC_ID__CAL_DSS_UPDATE,
			(uint8_t)VL53LB_HAP_INVALID_TUNING,
			(uint8_t)3U);
		return status;
	}

	for (i = 0U; i < VL53LB_DEF__RTN_DEFECT_MPX_SIZE; i++) {

		rtn_1x_good_spad_count +=
			vl53lb_hap_get_mpx_spad_count(
				(uint32_t)pdefect_map->rtn_mpx[i],
				VL53LB_DEF__MPX_DEFECT_RTN_1X_MASK);

		rtn_5x_good_spad_count +=
			vl53lb_hap_get_mpx_spad_count(
				(uint32_t)pdefect_map->rtn_mpx[i],
				VL53LB_DEF__MPX_DEFECT_RTN_5X_MASK);
	}

	if (rtn_1x_good_spad_count > VL53LB_DEF__RTN_1X_MAX_GOOD_SPADS) {
		rtn_1x_good_spad_count = VL53LB_DEF__RTN_1X_MAX_GOOD_SPADS;
		VL53LB_HAP_LOGD("rtn_1x_good_spad_count clipped to %u\n",
			rtn_1x_good_spad_count);
	}
	if (rtn_5x_good_spad_count > VL53LB_DEF__RTN_5X_MAX_GOOD_SPADS) {
		rtn_5x_good_spad_count = VL53LB_DEF__RTN_5X_MAX_GOOD_SPADS;
		VL53LB_HAP_LOGD("rtn_5x_good_spad_count clipped to %u\n",
			rtn_5x_good_spad_count);
	}

	pdefect_map->rtn_1x_good_spad_count = (uint8_t)rtn_1x_good_spad_count;
	pdefect_map->rtn_5x_good_spad_count = (uint8_t)rtn_5x_good_spad_count;

	tmp32u = rtn_1x_good_spad_count + rtn_5x_good_spad_count;

	pdss->dss_max_dark_effective_spads = (uint8_t)tmp32u;

	tmp32u = rtn_5x_good_spad_count * (uint32_t)pdss->spad__aperture_rtn;
	tmp32u += (rtn_1x_good_spad_count << 8U);

	if (tmp32u > 0xFFFFU) {
		tmp32u = 0xFFFFU;
		VL53LB_HAP_LOGD(
			"dss_max_light_effective_spads clipped to %u\n", tmp32u);
	}

	pdss->dss_max_light_effective_spads = (uint16_t)tmp32u;

	return status;
}

static inline void vl53lb_device_hist_pipe_cfg_init(
	struct vl53lb_hap_hist_pipe_cfg *pcfg)
{

	pcfg->hist_mode.mode_en            = 1U;
	pcfg->hist_mode.corr_target_select = 1U;
	pcfg->hist_mode.corr_amb_select    = 1U;

	pcfg->hist_start_bin_ref    =   0U;
	pcfg->hist_end_bin_ref      =  31;
	pcfg->hist_start_bin_rtn    =   0U;
	pcfg->hist_end_bin_rtn      = 127U;

	pcfg->xtalk_corr_temp_gain_factor  =   31U;

	pcfg->xtalk_corr_mode.mode_en      =    0U;
	pcfg->xtalk_corr_mode.src_select   =    0U;
	pcfg->xtalk_corr_mode.temp_comp_en =    1U;

	pcfg->xtalk_adaptive_scaler      = 6144U;
	pcfg->xtalk_margin_scaler        = 6144U;
	pcfg->xtalk_adaptive_start_bin   =    0U;
	pcfg->xtalk_adaptive_end_bin     =   19U;
	pcfg->xtalk_adaptive_lower.valid =    -5;
	pcfg->xtalk_adaptive_upper.valid =    -1;
	pcfg->xtalk_adaptive_edge_offset =    2U;

	pcfg->xtalk_shape_widen_left   =  32U;
	pcfg->xtalk_shape_widen_right  =  32U;

	pcfg->corr_snr_wrap_safety_events  =   0U;
	pcfg->corr_snr_thresh              = 100U;
	pcfg->corr_edge_thresh_min_ambient =  32U;
	pcfg->corr_edge_thresh_confidence  = 100U;
	pcfg->corr_closest_tgt_max_window  =   8U;
	pcfg->corr_closest_edge_max_window =   3U;

	pcfg->corr_filter_coeffs_data[0] =  512U;
	pcfg->corr_filter_coeffs_data[1] = 1024U;
	pcfg->corr_filter_coeffs_data[2] = 1024U;
	pcfg->corr_filter_coeffs_data[3] = 1024U;
	pcfg->corr_filter_coeffs_data[4] =  512U;
	pcfg->corr_filter_coeffs_size    =    5U;

	pcfg->pw_hist_search_start.offset = -2;
	pcfg->pw_hist_search_end.offset   =  4;
	pcfg->pw_hist_window_start.offset = -3;
	pcfg->pw_hist_window_end.offset   =  5U;
	pcfg->pw_hist_filter_half_width   =  4U;

	pcfg->rate_pulse_width_corr      =    0U;
	pcfg->rate_temp_gain_corr_factor =   31U;
	pcfg->rate_temp_corr_degc        =    23;
	pcfg->rate_gain_corr_factor      = 4096U;
	pcfg->rate_fractional_bits       =   12U;
	pcfg->rate_ctrl_temp_comp_en     =    0U;

	pcfg->range_gain_corr_factor    = 4096U;

	pcfg->range_ctrl.range_clip_en         = 1U;
	pcfg->range_ctrl.range_offset_corr_en  = 1U;
}

static inline void vl53lb_device_hist_pipe_cal_init(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate *prate,
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape *pshape)
{

	prate->mcps_per_spad_max     =  0U;
	prate->mcps_per_spad_min     =  0U;
	prate->mcps_per_spad_default =  0U;
	prate->mcps_frac_bits        = 14U;
	prate->silicon_temp_degc     =  23;

	pshape->lut_data[0]     =   0U;
	pshape->lut_data[1]     =  16U;
	pshape->lut_data[2]     = 128U;
	pshape->lut_data[3]     = 240U;
	pshape->lut_data[4]     = 255U;
	pshape->lut_data[5]     = 240U;
	pshape->lut_data[6]     = 128U;
	pshape->lut_data[7]     =  16U;

	pshape->lut_size        =   8U;
	pshape->lut_median_bin  =   4U;

	pshape->leaky_init[0]   =   0U;
	pshape->leaky_init[1]   =   0U;

	pshape->leaky_coeff[0]  =   0U;
	pshape->leaky_coeff[1]  =   0U;
}

int32_t vl53lb_device_cfg_set_distance_mode(
	uint32_t                      distance_mode,
	struct vl53lb_hap_device_cfg *pcfg)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	struct  vl53lb_hap_hist_pipe_cfg  *phip_cfg = &(pcfg->hist_pipe_cfg);

	switch (distance_mode) {

	case VL53LB_DISTANCE_MODE__SHORT:

		pcfg->pll_freq.req_pll_freq_mhz = 1000U << 6U;
		pcfg->vcsel_timing.histo_bin_width = 0U;
		pcfg->vcsel_timing.pulse_width = 3U;
		pcfg->timing.cal_select =
			(uint8_t)VL53LB_TIMING___CAL_SELECT__SHORT;

		phip_cfg->xtalk_adaptive_scaler   = 6144U;

		phip_cfg->xtalk_margin_scaler     = 4096U;

		phip_cfg->xtalk_shape_widen_left  =   32;

		phip_cfg->xtalk_shape_widen_right =   32;

		phip_cfg->rate_pulse_width_corr   =    0;
		phip_cfg->range_gain_corr_factor  = 4063U;

		break;

	case VL53LB_DISTANCE_MODE__MEDIUM:

		pcfg->pll_freq.req_pll_freq_mhz = 500U << 6U;
		pcfg->vcsel_timing.histo_bin_width = 0U;
		pcfg->vcsel_timing.pulse_width = 3U;
		pcfg->timing.cal_select =
			(uint8_t)VL53LB_TIMING___CAL_SELECT__MEDIUM;

		phip_cfg->xtalk_adaptive_scaler   = 6144U;

		phip_cfg->xtalk_margin_scaler     = 4096U;

		phip_cfg->xtalk_shape_widen_left  =   32;

		phip_cfg->xtalk_shape_widen_right =   32;

		phip_cfg->rate_pulse_width_corr   =    0;
		phip_cfg->range_gain_corr_factor  = 4059U;

		break;

	case VL53LB_DISTANCE_MODE__LONG:

		pcfg->pll_freq.req_pll_freq_mhz = 500U << 6U;
		pcfg->vcsel_timing.histo_bin_width = 1U;
		pcfg->vcsel_timing.pulse_width = 3U;
		pcfg->timing.cal_select =
			(uint8_t)VL53LB_TIMING___CAL_SELECT__LONG;

		phip_cfg->xtalk_adaptive_scaler   = 6144U;

		phip_cfg->xtalk_margin_scaler     = 4096U;

		phip_cfg->xtalk_shape_widen_left  =   32;

		phip_cfg->xtalk_shape_widen_right =   32;

		phip_cfg->rate_pulse_width_corr   =    0;
		phip_cfg->range_gain_corr_factor  = 4054U;

		break;

	case VL53LB_DISTANCE_MODE__EXTENDED:

		pcfg->pll_freq.req_pll_freq_mhz = (312U << 6U) + (1U << 5U);
		pcfg->vcsel_timing.histo_bin_width = 1U;
		pcfg->vcsel_timing.pulse_width = 3U;
		pcfg->timing.cal_select =
			(uint8_t)VL53LB_TIMING___CAL_SELECT__EXTENDED;

		phip_cfg->xtalk_adaptive_scaler   = 6144U;

		phip_cfg->xtalk_margin_scaler     = 4096U;

		phip_cfg->xtalk_shape_widen_left  =   32;

		phip_cfg->xtalk_shape_widen_right =   32;

		phip_cfg->rate_pulse_width_corr   =    0;
		phip_cfg->range_gain_corr_factor  = 4054U;

		break;

	default:
		status = vl53lb_hap_error_handler(
			VL53LB_HAP_COMMON_DATATYPE_ID,
			VL53LB_HAP_COMMON_FUNC_ID__SET_DISTANCE_MODE,
			(uint8_t)VL53LB_HAP_INVALID_DISTANCE_MODE,
			(uint8_t)1U);
		break;
	}

	return status;
}

uint32_t vl53lb_device_cfg_get_distance_mode(
	struct  vl53lb_hap_device_cfg  *pcfg)
{

	uint32_t bin_width    = (uint32_t)pcfg->vcsel_timing.histo_bin_width;
	uint32_t pll_freq_q6  = (uint32_t)pcfg->pll_freq.req_pll_freq_mhz;
	uint32_t pll_freq_mhz = 0U;
	uint32_t idx          = 3U;

	static const uint32_t mode_list[VL53LB_MODE_SIZE] = {
		VL53LB_DISTANCE_MODE__EXTENDED,

		VL53LB_DISTANCE_MODE__LONG,

		VL53LB_DISTANCE_MODE__MEDIUM,

		VL53LB_DISTANCE_MODE__INVALID,

		VL53LB_DISTANCE_MODE__SHORT,

	};

	pll_freq_q6 >>= bin_width;
	pll_freq_mhz = ((pll_freq_q6 + VL53LB_PLL_FREQ_ROUNDING) /
		VL53LB_PLL_FREQ_DIV_MHZ);
	idx = (pll_freq_mhz / VL53LB_MODE_BUCKET_MHZ);

	if (idx >= VL53LB_MODE_SIZE) {

		VL53LB_HAP_LOGD(
			"Index out of range, clamping to invalid distance-mode");
		return VL53LB_DISTANCE_MODE__INVALID;
	}

	return mode_list[idx];
}

int32_t vl53lb_device_cfg_init(
	uint32_t                        distance_mode,
	struct vl53lb_hap_device_cfg   *pcfg)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	pcfg->timing.req_tint = 28300U;

	pcfg->vcsel_timing.tactive = 15U;
	pcfg->vcsel_timing.tblank = 0U;
	pcfg->vcsel_timing.tamb_deadtime = 2U;
	pcfg->vcsel_timing.ambient_window = 88U;
	pcfg->vcsel_timing.ranging_window_multiple = 3U;

	vl53lb_device_hist_pipe_cfg_init(
		&(pcfg->hist_pipe_cfg));

	vl53lb_device_hist_pipe_cal_init(
		&(pcfg->xtalk_rate),
		&(pcfg->xtalk_shape));

	pcfg->dss.tgt_rate_upper_thresh_mcps = 30U << 4U;

	pcfg->dss.tgt_rate_lower_thresh_mcps = 20U << 4U;

	pcfg->dss.min_spads_mpx =   51U;

	pcfg->dss.max_spads_mpx = 3277U;

	status =
		vl53lb_device_cfg_set_distance_mode(
			distance_mode,
			pcfg);

	return status;
}

int32_t vl53lb_hap_cfg_meta_init(
	struct  vl53lb_hap_algo_input  *pdevice)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	struct  vl53lb_hap_cfg_meta_data  *pcfg_meta = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HAP_COMMON_DATATYPE_ID,
			VL53LB_HAP_COMMON_FUNC_ID__CFG_META_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pcfg_meta = &(pdevice->results.cfg_meta);
	pcfg_meta->distance_mode =
		vl53lb_device_cfg_get_distance_mode(
			&(pdevice->cfg));
	pcfg_meta->cal_select = pdevice->cfg.timing.cal_select;

	return status;
}
