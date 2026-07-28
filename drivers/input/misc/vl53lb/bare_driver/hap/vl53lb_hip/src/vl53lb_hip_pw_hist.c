/*******************************************************************************
* @file    vl53lb_hip_pw_hist.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"

#include "vl53lb_hip_pw_hist_errors.h"
#include "vl53lb_hip_pw_hist_version.h"
#include "vl53lb_hip_pw_hist_internal.h"
#include "vl53lb_hip_pw_hist.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_hip_pw_hist_get_version(
		struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_PW_HIST_ID,
			VL53LB_HIP_PW_HIST_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_HIP_PW_HIST_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_PW_HIST_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_PW_HIST_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_PW_HIST_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_pw_hist_main(
	struct  vl53lb_hap_algo_input       *pdevice,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hap_hist_data        *pxtalk,
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_pw_hist_algo     *palgo,
	struct  vl53lb_hip_pw_hist_work     *pwork)
{

	int32_t status = VL53LB_HAP_NO_ERR;

	struct  vl53lb_hap_hist_pipe_cfg  *pcfg = NULL;

	 if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_PW_HIST_ID,
			VL53LB_HIP_PW_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (phist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_PW_HIST_ID,
			VL53LB_HIP_PW_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (ptgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_PW_HIST_ID,
			VL53LB_HIP_PW_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (palgo == NULL) {
	status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_PW_HIST_ID,
			VL53LB_HIP_PW_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_PW_HIST_ID,
			VL53LB_HIP_PW_HIST_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)5);
		return status;
	}

	pcfg = &(pdevice->cfg.hist_pipe_cfg);

	vl53lb_hip_pw_hist_init_input(
		pcfg,
		phist,
		palgo);

	vl53lb_hip_pw_hist_init_window(
		pcfg,
		ptgt,
		palgo);

	if (pxtalk == NULL) {
		palgo->ip.pw_hist_ctrl_xtalk_en = 0U;
		VL53LB_HAP_LOGD("pxtalk is NULL, disabling xtalk correction");
	}

	vl53lb_hip_pw_hist_clear(
		ptgt,
		pwork);

	if (ptgt->corr.peak_location >= (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS) {
		VL53LB_HAP_LOGD(
			"peak location invalid, skipping PW Hist algo");
		return status;
	}

	vl53lb_hip_pw_hist_filter(
		phist,
		palgo,
		pwork);

	vl53lb_hip_pw_hist_search(
		ptgt,
		palgo,
		pwork);

	vl53lb_hip_pw_hist_events(
		phist,
		pxtalk,
		ptgt,
		palgo,
		pwork);

	return status;
}
