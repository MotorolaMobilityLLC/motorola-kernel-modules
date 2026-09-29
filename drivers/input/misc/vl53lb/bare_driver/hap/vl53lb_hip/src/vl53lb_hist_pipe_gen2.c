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
#include "vl53lb_hip_double_reflection_filter.h"

#include "vl53lb_xc1_defs.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xtalk_cal_gen1.h"

#include "vl53lb_hip2_errors.h"
#include "vl53lb_hip2_version.h"
#include "vl53lb_hip2_base.h"
#include "vl53lb_hip2_config.h"
#include "vl53lb_hip2_mapper.h"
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
		vl53lb_hip_double_reflection_filter_get_version(
			&(pversion->dbl_refl_version));
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"vl53lb_hip_double_reflection_filter_get_version() failed\n");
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

int32_t vl53lb_hist_pipe_gen2_adaptive_init_buffer(
	struct  vl53lb_hap_algo_input  *pdevice,
	uint8_t                        *pbuff,
	uint32_t                        buff_size)
{

	int32_t status     = VL53LB_HIP2_NO_ERROR;
	uint32_t data_size = 0U;
	uint32_t sz_bytes  = VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIST_PIPE_GEN2_ID,
			VL53LB_HIP2_FUNC_ID__ADAPTIVE_INIT_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}
	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_INIT_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u, Actual: %u\n",
			sz_bytes, buff_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_INIT_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)3U);
		return status;
	}

	vl53lb_hip2_clear_rng_xtalk_data(
		1U,

		&(pdevice->cfg.xtalk_rate),
		&(pdevice->results.rng_xtalk));

	data_size =
		vl53lb_hap_rng_xtalk_data_encode(
			&(pdevice->results.rng_xtalk),
			&pbuff[0]);

	if (data_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Encoded data size invalid - Expected: %u, Actual: %u\n",
			sz_bytes, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_INIT_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)4U);
		return status;
	}

	return status;
}

int32_t vl53lb_hist_pipe_gen2_adaptive_encode_buffer(
	struct  vl53lb_hap_algo_input  *pdevice,
	uint8_t                        *pbuff,
	uint32_t                        buff_size)
{

	int32_t  status    = VL53LB_HIP2_NO_ERROR;
	uint32_t data_size = 0U;
	uint32_t sz_bytes  = VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}
	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u, Actual: %u\n",
			sz_bytes, buff_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)3U);
		return status;
	}

	data_size =
		vl53lb_hap_rng_xtalk_data_encode(
			&(pdevice->results.rng_xtalk),
			&pbuff[0]);

	if (data_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Encoded data size invalid - Expected: %u, Actual: %u\n",
			sz_bytes, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_ENCODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)4U);
		return status;
	}

	return status;
}

int32_t vl53lb_hist_pipe_gen2_adaptive_decode_buffer(
	uint8_t                        *pbuff,
	uint32_t                        buff_size,
	struct  vl53lb_hap_algo_input  *pdevice)
{

	int32_t  status    = VL53LB_HIP2_NO_ERROR;
	uint32_t data_size = 0U;
	uint32_t sz_bytes  = VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE;

	if (pbuff == NULL) {
		VL53LB_HAP_LOGD("pbuff is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_DECODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (buff_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u, Actual: %u\n",
			sz_bytes, buff_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_DECODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)2U);
		return status;
	}
	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_DECODE_BUF,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3U);
		return status;
	}

	data_size =
		vl53lb_hap_rng_xtalk_data_decode(
			&pbuff[0],
			&(pdevice->results.rng_xtalk));

	if (data_size != sz_bytes) {
		VL53LB_HAP_LOGE(
			"Decoded data size invalid - Expected: %u, Actual: %u\n",
			sz_bytes, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HIST_PIPE_GEN2_ID,
			(uint8_t)VL53LB_HIP2_FUNC_ID__ADAPTIVE_DECODE_BUF,
			(uint8_t)VL53LB_HAP_INVALID_BUFFER_SIZE,
			(uint8_t)4U);
		return status;
	}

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
	if (status < VL53LB_HIP2_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"rtn::vl53lb_hist_pipe_gen2_base() failed\n");
		return status;
	}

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
