/*******************************************************************************
* @file    vl53lb_hip2_base.c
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
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xtalk_shape.h"
#include "vl53lb_hip_xtalk_histogram.h"
#include "vl53lb_hip_xtalk_correction.h"
#include "vl53lb_hip_xtalk_monitor.h"
#include "vl53lb_hip_corr_gen1.h"
#include "vl53lb_hip_pw_hist.h"
#include "vl53lb_hip_rng_sigma_est.h"
#include "vl53lb_hip_reflectance_estimator.h"
#include "vl53lb_hip_double_reflection_filter.h"
#include "vl53lb_xtalk_cal_gen1.h"

#include "vl53lb_hip2_defs.h"
#include "vl53lb_hip2_luts.h"
#include "vl53lb_hip2_errors.h"
#include "vl53lb_hip2_version.h"
#include "vl53lb_hip2_config.h"
#include "vl53lb_hip2_internal.h"
#include "vl53lb_hip2_base.h"

int32_t vl53lb_hip2_start_rng_init(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_hip2_work       *pwork,
	struct  vl53lb_xc1_algo        *pcal)
{

	int32_t status = VL53LB_HIP2_NO_ERROR;

	status =
		vl53lb_hip_corr_gen1_start_rng_init(
			pdevice,
			&(palgo->corr),
			&(pwork->corr));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_corr_gen1_start_rng_init() failed\n");
		return status;
	}

	if (pdevice->cfg.hist_pipe_cfg.xtalk_corr_mode.mode_en > 0U) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_shape_decode()\n");
		status =
			vl53lb_hip_xtalk_shape_decode(
				pdevice,
				&(palgo->xshape),
				&(palgo->shape));
		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"vl53lb_hip_xtalk_shape_decode() failed\n");
			return status;
		}
	} else {
		memset(
			&(palgo->shape),
			0U,
			sizeof(struct vl53lb_hap_xtalk_shape_data));
		palgo->shape.shape_no_of_bins = VL53LB_DEF__SHAPE_MAX_BINS;
	}

	status =
		vl53lb_hip_xtalk_monitor_start_rng_init(
			pdevice,
			&(palgo->xmon));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_monitor_start_rng_init() failed\n");
		return status;
	}

	status =
		vl53lb_hip_reflectance_estimator_start_rng_init(
			pdevice,
			&(palgo->refl_est));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_reflectance_estimator_start_rng_init() failed\n");
		return status;
	}

	if (pcal == NULL) {
		VL53LB_HAP_LOGD(
			"xtalk_cal::pointer_null() skipping\n");
		return status;
	}

	status =
		vl53lb_xtalk_cal_gen1_init(
			pcal);

	vl53lb_hip2_clear_rng_xtalk_data(
		0U,

		&(pdevice->cfg.xtalk_rate),
		&(pdevice->results.rng_xtalk));

	return status;
}

int32_t vl53lb_hip2_target_processing(
	uint32_t                             hist__type,
	uint32_t 					         cal_select,
	struct  vl53lb_hap_algo_input       *pdevice,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hip2_algo            *palgo,
	struct  vl53lb_hip2_work            *pwork,
	struct  vl53lb_hap_rng_target_data  *ptarget)
{

	int32_t status = VL53LB_HIP2_NO_ERROR;

	vl53lb_hip2_peak_rate(
		phist,
		&(pdevice->results.hist_meta),
		&(pdevice->cfg.hist_pipe_cfg),
		&(pdevice->results.rng_common),
		&(pwork->rate),
		ptarget);

	status =
		vl53lb_hip_rng_sigma_est_main(
			pdevice,
			&(pdevice->results.ref_target),
			ptarget,
			&(palgo->rng_se));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_rng_sigma_est_main() failed\n");
		return status;
	}

	vl53lb_hip2_median_range(
		hist__type,
		pdevice->cal.cal_offset.median_range_mm[cal_select],
		&(pdevice->cfg.hist_pipe_cfg),
		&(pdevice->results.hist_meta),
		&(pdevice->results.ref_target),
		ptarget);

	status =
		vl53lb_hip_reflectance_estimator_main(
			pdevice,
			&(palgo->refl_est),
			ptarget);

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_reflectance_estimator_main() failed\n");
		return status;
	}

	vl53lb_hip2_target_status(
		&(palgo->cfg.checkers),
		phist,
		ptarget);

	return status;
}

int32_t vl53lb_hip2_base(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hap_hist_data   *phist,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_hip2_work       *pwork)
{

	int32_t  status        = VL53LB_HIP2_NO_ERROR;
	uint32_t cal_select    = 0U;
	uint32_t peak_status   = 0U;
	uint32_t target_status = 0U;
	int32_t  median_bin    = 0;
	uint32_t hist__type    = VL53LB_HIST_TYPE__INVALID;

	struct  vl53lb_hap_calibration_offset  *pcal     = NULL;
	struct  vl53lb_hap_hist_pipe_cfg       *pcfg     = NULL;
	struct  vl53lb_hap_hist_meta_data      *pmeta    = NULL;
	struct  vl53lb_hap_rng_common_data     *pcommon  = NULL;
	struct  vl53lb_hap_rng_channel_data    *pchannel = NULL;
	struct  vl53lb_hap_rng_target_data     *ptarget  = NULL;

	pcal     = &(pdevice->cal.cal_offset);
	pcfg     = &(pdevice->cfg.hist_pipe_cfg);
	pmeta    = &(pdevice->results.hist_meta);
	pcommon  = &(pdevice->results.rng_common);
	pchannel = &(pdevice->results.rtn_channel);

	hist__type = phist->channel.hist__type;
	cal_select = pdevice->results.cfg_meta.cal_select;

	if (cal_select >= VL53LB_DEF__CAL_OFFSET__DATA_SETS) {
		VL53LB_HAP_LOGD(
			"cal_select out of range\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__BASE,
			(uint8_t)VL53LB_HAP_INVALID_CAL_SELECT,
			(uint8_t)1U);
		return status;
	}

	pcommon->rate_fractional_bits = pcfg->rate_fractional_bits;

	vl53lb_hip2_clear_rng_xtalk_data(
		0U,

		&(pdevice->cfg.xtalk_rate),
		&(pdevice->results.rng_xtalk));

	vl53lb_hip2_clear_xtalk_hist_data(
		phist,
		&(pwork->hist_xtalk));

	status =
		vl53lb_hip_maths_hist_amb_bin_events(
			pmeta,
			phist);

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_maths_hist_amb_bin_events() failed\n");
		return status;
	}

	pchannel->effective_spad_count =
		phist->channel.hist__effective_spad_count;
	pchannel->rng__zone_id =
		phist->channel.hist__zone_id;

	vl53lb_hip2_ambient_rate(
		phist,
		pmeta,
		pcommon,
		pchannel);

	status =
		vl53lb_hip_corr_gen1_min_value(
			pdevice,
			phist,
			&(palgo->corr),
			&(pwork->corr));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_corr_gen1_min_value() failed\n");
		return status;
	}

	ptarget  = &(pdevice->results.xmon_target);

	if (hist__type == VL53LB_HIST_TYPE__RTN_ARRAY) {

		status =
			vl53lb_hip_corr_gen1_xtalk_edge(
				pdevice,
				&(palgo->corr),
				&(pwork->corr));

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"vl53lb_hip_corr_gen1_xtalk_edge() failed\n");
			return status;
		}

		status =
			vl53lb_hip_corr_gen1_xtalk_window(
				pdevice,
				phist,
				&(palgo->corr),
				&(pwork->corr));

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"vl53lb_hip_corr_gen1_xtalk_window() failed\n");
			return status;
		}

		if (pdevice->results.xmon_target.corr.peak_status > 0U) {

			status =
				vl53lb_hip_pw_hist_main(
					pdevice,
					phist,

					&(pwork->hist_xtalk),

					ptarget,
					&(palgo->pw_hist),
					&(pwork->pw_hist));

			if (status < VL53LB_HIP2_NO_ERROR) {
				VL53LB_HAP_LOGD(
					"vl53lb_hip_pw_hist_main() failed\n");
					return status;
				}
		}

		if (ptarget->range.median_bin != VL53LB_DEF__HIP_INVALID_BIN_LOCATION) {

			status =
				vl53lb_hip2_target_processing(
					hist__type,
					cal_select,
					pdevice,
					phist,

					palgo,
					pwork,
					ptarget);

			if (status < VL53LB_HIP2_NO_ERROR) {
				VL53LB_HAP_LOGD(
					"vl53lb_hip2_target_processing() failed\n");
					return status;
			}

		}

		status =
			vl53lb_hip_xtalk_monitor_main(
				pdevice,
				&(palgo->xmon),
				phist);

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"vl53lb_hip_xtalk_monitor_main() failed\n");
			return status;
		}

		status =
			vl53lb_hip_xtalk_monitor_flag(
				pdevice,
				&(palgo->xmon));

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"vl53lb_hip_xtalk_monitor_flag() failed\n");
			return status;
		}
	}

	ptarget  = &(pwork->target);

	status =
		vl53lb_hip_xtalk_histogram_main(
			pdevice,
			phist,
			&(palgo->shape),
			&(pwork->xtalk_hist),
			&(pwork->hist_xtalk));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_histogram_main() failed\n");
		return status;
	}

	status =
		vl53lb_hip_xtalk_correction_main(
			pdevice,
			phist,
			&(pwork->hist_xtalk),
			&(pwork->hist_xcorr));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_correction_main() failed\n");
		return status;
	}

	status =
		vl53lb_hip_corr_gen1_peak_init(
			pdevice,
			&(pwork->hist_xcorr),

			&(pwork->hist_xtalk),

			&(palgo->corr),
			&(pwork->corr));

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_corr_gen1_peak_init() failed\n");
		return status;
	}

	pdevice->results.rtn_targets.max_targets =
		VL53LB_DEF__MAX_TARGETS_PER_ZONE;
	pdevice->results.rtn_targets.median_range_src =
		(uint32_t)pcfg->hist_mode.corr_target_select;

	do {

		status =
			vl53lb_hip_corr_gen1_peak_finder(
				pdevice,
				&(palgo->corr),
				&(pwork->corr),
				ptarget);

		peak_status = ptarget->corr.peak_status;
		target_status = 0U;

		if ((peak_status > 0U) && (status == VL53LB_HIP2_NO_ERROR)) {

			status =
				vl53lb_hip_pw_hist_main(
					pdevice,
					&(pwork->hist_xcorr),

					&(pwork->hist_xtalk),

					ptarget,
					&(palgo->pw_hist),
					&(pwork->pw_hist));

			median_bin = pwork->target.range.median_bin;

			if ((status == VL53LB_HIP2_NO_ERROR) &&
				(median_bin != VL53LB_DEF__HIP_INVALID_BIN_LOCATION)) {

				vl53lb_hip2_peak_rate(
					phist,
					pmeta,
					pcfg,
					pcommon,
					&(pwork->rate),
					ptarget);

				status =
					vl53lb_hip_rng_sigma_est_main(
						pdevice,
						&(pdevice->results.ref_target),
						ptarget,
						&(palgo->rng_se));

				if (status < VL53LB_HIP2_NO_ERROR) {
					VL53LB_HAP_LOGD(
						"vl53lb_hip_rng_sigma_est_main() failed\n");
					return status;
				}

				vl53lb_hip2_median_range(
					hist__type,
					pcal->median_range_mm[cal_select],
					pcfg,
					pmeta,
					&(pdevice->results.ref_target),
					ptarget);

				status =
					vl53lb_hip_reflectance_estimator_main(
						pdevice,
						&(palgo->refl_est),
						ptarget);

				if (status < VL53LB_HIP2_NO_ERROR) {
					VL53LB_HAP_LOGD(
						"vl53lb_hip_reflectance_estimator_main() failed\n");
					return status;
				}

				vl53lb_hip2_target_status(
					&(palgo->cfg.checkers),
					phist,
					ptarget);

				target_status = ptarget->range.target_status;

				status =
					vl53lb_hip_corr_gen1_save_target(
						ptarget,
						pdevice);
			}
		}

		if ((peak_status > 0U) &&
				(status == VL53LB_HIP2_NO_ERROR)) {
			status =
				vl53lb_hip_corr_gen1_peak_subtract(
					ptarget,
					&(palgo->corr),
					&(pwork->corr));
		}

	} while ((status == VL53LB_HIP2_NO_ERROR) &&
		(peak_status != 0U) &&
		(target_status != VL53LB_TARGET_STATUS__VALID_PILE_UP));

	if (hist__type == VL53LB_HIST_TYPE__RTN_ARRAY) {
		status =
			vl53lb_hip_double_reflection_filter_main(
				pdevice,
				&(palgo->dbl_refl));
	}

	return status;
}
