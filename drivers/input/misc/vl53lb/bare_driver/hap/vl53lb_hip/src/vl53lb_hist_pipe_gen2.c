/*******************************************************************************
* @file    vl53lb_hist_pipe_gen2.c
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

#include "vl53lb_xc1_defs.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xtalk_cal_gen1.h"

#include "vl53lb_hip2_errors.h"
#include "vl53lb_hip2_version.h"
#include "vl53lb_hip2_base.h"
#include "vl53lb_hip2_config.h"
#include "vl53lb_hip2_internal.h"

#include "vl53lb_hist_pipe_gen2.h"

int32_t vl53lb_hist_pipe_gen2_get_version(
	struct vl53lb_hip2_version   *pversion)
{

	int32_t status = VL53LB_HIP2_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->hip_version.major = VL53LB_HIP2_DEF__VERSION__MAJOR;
	pversion->hip_version.minor = VL53LB_HIP2_DEF__VERSION__MINOR;
	pversion->hip_version.build = VL53LB_HIP2_DEF__VERSION__BUILD;
	pversion->hip_version.revision = VL53LB_HIP2_DEF__VERSION__REVISION;

	status =
		vl53lb_hip_maths_get_version(
			&(pversion->hip_maths_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_maths_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hap_common_get_version(
			&(pversion->common_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hap_common_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_maths_get_version(
			&(pversion->hap_maths_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_maths_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_corr_gen1_get_version(
			&(pversion->corr_gen1_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_corr_gen1_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_pw_hist_get_version(
			&(pversion->pw_hist_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_pw_hist_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_rng_sigma_est_get_version(
			&(pversion->rng_sigma_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_rng_sigma_est_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_reflectance_estimator_get_version(
			&(pversion->refl_est_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_reflectance_estimator_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_xtalk_correction_get_version(
			&(pversion->xtalk_correction_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_correction_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_xtalk_shape_get_version(
			&(pversion->xtalk_shape_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_shape_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_xtalk_histogram_get_version(
			&(pversion->xtalk_hist_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_histogram_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_hip_xtalk_monitor_get_version(
			&(pversion->xtalk_monitor_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_xtalk_monitor_get_version() failed\n");
		return status;
	}

	status =
		vl53lb_xc1_get_version(
			&(pversion->xtalk_calibration_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_xc1_get_version() failed\n");
		return status;
	}

	return status;
}

int32_t vl53lb_hist_pipe_gen2_set_config(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal)
{

	int32_t status = VL53LB_HIP2_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__SET_CONFIG,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	status =
		vl53lb_hap_cfg_meta_init(
			pdevice);

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hap_cfg_meta_init() failed\n");
		return status;
	}

	status =
		vl53lb_hip2_set_config(
			pdevice->results.cfg_meta.distance_mode,
			palgo,
			pcal);

	return status;
}

int32_t vl53lb_hist_pipe_gen2_set_defaults(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal)
{

	int32_t status = VL53LB_HIP2_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	vl53lb_hip2_set_defaults(
		palgo,
		pcal);

	if (pcal == NULL) {
		VL53LB_HAP_LOGD(
			"xtalk_cal::pointer_null() skipping\n");
		return status;
	}

	status =
		vl53lb_xc1_set_defaults(
			pcal);

	return status;
}

int32_t vl53lb_hist_pipe_gen2_main(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_hip2_work       *pwork,
	struct  vl53lb_xc1_algo        *pcal)
{

	int32_t status = VL53LB_HIP2_NO_ERROR;

	status =
		vl53lb_hip2_check_input(
			VL53LB_HIP2_FUNC_ID__MAIN,
			pdevice,
			palgo,
			pwork);

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip2_check_input() failed\n");
		return status;
	}

	if (palgo->ip.hip_start_rng_init_en > 0U) {

		status =
			vl53lb_hip2_start_rng_init(
				pdevice,
				palgo,
				pwork,
				pcal);

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"vl53lb_hip2_start_rng_init() failed\n");
			return status;
		}

		palgo->ip.hip_start_rng_init_en = 0U;
	}

	vl53lb_hip2_clear_rng_channel_data(&(pdevice->results.ref_channel));
	vl53lb_hip2_clear_rng_target_data(&(pdevice->results.ref_target));

	status =
		vl53lb_hip2_base(
			pdevice,
			&(pdevice->results.ref_hist),
			palgo,
			pwork);

	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"ref::vl53lb_hist_pipe_gen2_base() failed\n");
		return status;
	}

	memcpy(
		&(pdevice->results.ref_channel),

		&(pdevice->results.rtn_channel),

		sizeof(struct vl53lb_hap_rng_channel_data));
	memcpy(
		&(pdevice->results.ref_target),

		&(pdevice->results.rtn_targets.targets[0]),

		sizeof(struct vl53lb_hap_rng_target_data));

	status =
		vl53lb_hip2_base(
			pdevice,
			&(pdevice->results.rtn_hist),
			palgo,
			pwork);

	if (pcal == NULL) {
		VL53LB_HAP_LOGD(
			"xtalk_cal::pointer_null() skipping\n");
		return status;
	}

	if (palgo->ip.hip_xtalk_cal_en == 1U) {

		status =
			vl53lb_xtalk_cal_gen1_update(
				pdevice,
				pcal);

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"xtalk_cal::vl53lb_xtalk_cal_gen1_update() failed\n");
			return status;
		}

		if (palgo->cfg.xtalk_cal.monitor_en > 0U) {

			status =
				vl53lb_xtalk_cal_gen1_monitor_update(
					pdevice,
					pcal);
		}
	}

	return status;
}

int32_t vl53lb_hist_pipe_gen2_fini(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal)
{

	int32_t  status = VL53LB_HIP2_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__FINI,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__FINI,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pcal == NULL) {
		VL53LB_HAP_LOGD(
			"xtalk_cal::pointer_null() skipping\n");
		return status;
	}

	if (palgo->ip.hip_xtalk_cal_en > 0U) {

		status =
			vl53lb_xtalk_cal_gen1_fini(
				pcal);

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"xtalk_cal::vl53lb_xtalk_cal_gen1_fini() failed\n");
			return status;
		}

		status =
			vl53lb_xtalk_cal_gen1_lut(
				pcal);

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"xtalk_cal::vl53lb_xtalk_cal_gen1_lut() failed\n");
			return status;
		}

		if (palgo->cfg.xtalk_cal.monitor_en > 0U) {

			status =
				vl53lb_xtalk_cal_gen1_monitor_fini(
					pcal);

			if (status < VL53LB_HIP2_NO_ERROR) {
				VL53LB_HAP_LOGD(
					"xtalk_cal::vl53lb_xtalk_cal_gen1_monitor_fini() failed\n");
				return status;
			}
		}

		status =
			vl53lb_xtalk_cal_gen1_copy(
				pdevice,
				pcal);

		if (status < VL53LB_HIP2_NO_ERROR) {
			VL53LB_HAP_LOGD(
				"xtalk_cal::vl53lb_xtalk_cal_gen1_copy() failed\n");
			return status;
		}
	}

	return status;
}
