/*******************************************************************************
* @file    vl53lb_hip2_config.c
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
#include "vl53lb_hip_xshape_maps.h"
#include "vl53lb_hip_corr1_luts.h"
#include "vl53lb_hip_corr1_maps.h"
#include "vl53lb_hip_rng_se_maps.h"
#include "vl53lb_hip_drf_maps.h"

#include "vl53lb_hip2_defs.h"
#include "vl53lb_hip2_luts.h"
#include "vl53lb_hip2_errors.h"
#include "vl53lb_hip2_config.h"

void vl53lb_hip2_set_defaults(
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal)
{

	struct vl53lb_hip2_checker_cfg  *pchecker      = NULL;
	struct vl53lb_hip2_cfg_data     *phip2_cfg     = &(palgo->cfg);
	struct vl53lb_hip_xshape_cfg    *pxshape_cfg   = &(palgo->xshape.cfg);
	struct vl53lb_hip_corr1_cfg     *pcorr_cfg     = &(palgo->corr.cfg);
	struct vl53lb_hip_xmon_cfg      *pxmon_cfg     = &(palgo->xmon.cfg);
	struct vl53lb_hip_refl_est_cfg  *prefl_est_cfg = &(palgo->refl_est.cfg);
	struct vl53lb_hip_refl_est_ip   *prefl_est_ip  = &(palgo->refl_est.ip);
	struct vl53lb_hip_drf_cfg       *pdbl_refl_cfg = &(palgo->dbl_refl.cfg);

	phip2_cfg->checkers.max_checkers =
		VL53LB_DEF__HIP2_MAX_TARGET_CHECKERS;
	phip2_cfg->checkers.no_of_checkers  = 2U;

	pchecker = &(phip2_cfg->checkers.data[0]);

	pchecker->mode = VL53LB_HIP2_CHECKER_MODE__GREATER_THAN;
	pchecker->type = VL53LB_HIP2_CHECKER_TYPE__SNR;
	pchecker->distance_thresh_min       = (-300 * 4);
	pchecker->distance_thresh_max       = (16 * 4);
	pchecker->snr_thresh                = (1000U << 4U);
	pchecker->rate_mcps_per_spad_thresh = 0U;
	pchecker->reflectance_pc_thresh = 0U;

	pchecker->target_status =
		VL53LB_TARGET_STATUS__VALID_PILE_UP;

	pchecker = &(phip2_cfg->checkers.data[1]);

	pchecker->mode = VL53LB_HIP2_CHECKER_MODE__LESS_THAN;
	pchecker->type = VL53LB_HIP2_CHECKER_TYPE__RATE;
	pchecker->distance_thresh_min       = (-25 * 4);
	pchecker->distance_thresh_max       = (25 * 4);
	pchecker->snr_thresh                = 0U;

	pchecker->rate_mcps_per_spad_thresh = 819U;
	pchecker->reflectance_pc_thresh     = 0U;
	pchecker->target_status =
		VL53LB_TARGET_STATUS__VALID_XTALK;

	pchecker = &(phip2_cfg->checkers.data[2]);

	pchecker->mode = VL53LB_HIP2_CHECKER_MODE__GREATER_THAN;
	pchecker->type = VL53LB_HIP2_CHECKER_TYPE__REFLECTANCE;
	pchecker->distance_thresh_min       = (25 * 4);
	pchecker->distance_thresh_max       = (1250 * 4);
	pchecker->snr_thresh                = 0U;
	pchecker->rate_mcps_per_spad_thresh = 0U;

	pchecker->reflectance_pc_thresh     = 320U;
	pchecker->target_status =
		VL53LB_TARGET_STATUS__VALID_HIGH_REFLECTANCE;

	phip2_cfg->xtalk_cal.monitor_en = 0U;

	pxshape_cfg->leaky_init_scale_factor[0] = 4096U;
	pxshape_cfg->leaky_init_scale_factor[1] = 4096U;

	pcorr_cfg->corr_rectangular_pulse_en = 0U;
	pcorr_cfg->corr_shape_peak_location  = 12;
	pcorr_cfg->corr_shape_widen_left     = 128U;

	pcorr_cfg->corr_shape_widen_right    = 128U;

	pcorr_cfg->corr_peak_sigma_coeff     = 2U << 4U;

	pcorr_cfg->corr_window_thresh_scaler = 2048U;

	pcorr_cfg->corr_window_max_size      = 12;
	pcorr_cfg->corr_gradient_snr_thresh  = 0U << 4U;

	pcorr_cfg->corr_gradient_max_window  = 3;

	pxmon_cfg->xmon_change_max_samples             = 1U;
	pxmon_cfg->xmon_change_confidence_thresh_upper = 56U;
	pxmon_cfg->xmon_change_confidence_thresh_lower = 80U;
	pxmon_cfg->xadapt_update_mode_sel              = 1U;

	prefl_est_cfg->rate_ctrl_temp_comp_en     = 1U;
	prefl_est_cfg->rate_temp_gain_corr_factor = 31;

	prefl_est_ip->coverglass_transmission = 4096U;

	pdbl_refl_cfg->drf_range_mm_thresh_lower     = (int32_t)(50 * 4);
	pdbl_refl_cfg->drf_range_mm_thresh_upper     = (int32_t)(1250 * 4);
	pdbl_refl_cfg->drf_range_ratio_thresh_lower  = 1843U;

	pdbl_refl_cfg->drf_range_ratio_thresh_upper  = 2560U;

	pdbl_refl_cfg->drf_events_ratio_thresh_upper = 1638U;

	(void)vl53lb_hip2_set_config(
		VL53LB_DISTANCE_MODE__LONG,
		palgo,
		pcal);
}

int32_t vl53lb_hip2_set_config(
	uint32_t                        distance_mode,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal)
{
	int32_t status = VL53LB_HAP_NO_ERR;

	struct vl53lb_hip_xmon_cfg    *pxmon_cfg = &(palgo->xmon.cfg);
	struct vl53lb_hip_rng_se_cfg  *prse_cfg  = &(palgo->rng_se.cfg);

	palgo->ip.hip_start_rng_init_en  = 1U;
	palgo->ip.hip_xtalk_cal_en = (pcal == NULL) ? 0U : 1U;

	switch (distance_mode) {

	case VL53LB_DISTANCE_MODE__SHORT:
		pxmon_cfg->xmon_rate_gain_corr_factor =  4096U;
		pxmon_cfg->xmon_thresh_max_width_bins =     16;

		pxmon_cfg->xmon_thresh_max_range_mm   = (int32_t)(35 * 4);
		prse_cfg->rng_sigma_est_coeff        = 18227U;
		break;

	case VL53LB_DISTANCE_MODE__MEDIUM:
		pxmon_cfg->xmon_rate_gain_corr_factor =  4096U;
		pxmon_cfg->xmon_thresh_max_width_bins =     16;

		pxmon_cfg->xmon_thresh_max_range_mm   = (int32_t)(50 * 4);
		prse_cfg->rng_sigma_est_coeff         = 11469U;
		break;

	case VL53LB_DISTANCE_MODE__LONG:
		pxmon_cfg->xmon_rate_gain_corr_factor =  4096U;
		pxmon_cfg->xmon_thresh_max_width_bins =     16;

		pxmon_cfg->xmon_thresh_max_range_mm   = (int32_t)(50 * 4);
		prse_cfg->rng_sigma_est_coeff         = 11428U;
		break;

	case VL53LB_DISTANCE_MODE__EXTENDED:
		pxmon_cfg->xmon_rate_gain_corr_factor =  4096U;
		pxmon_cfg->xmon_thresh_max_width_bins =     16;

		pxmon_cfg->xmon_thresh_max_range_mm   = (int32_t)(50 * 4);
		prse_cfg->rng_sigma_est_coeff         = 11428U;
		break;

	default:
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_INVALID_DISTANCE_MODE,
			(uint8_t)1U);
		break;
	}

	return status;
}
