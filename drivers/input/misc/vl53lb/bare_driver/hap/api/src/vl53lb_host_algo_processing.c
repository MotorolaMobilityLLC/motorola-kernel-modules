/*******************************************************************************
* @file    vl53lb_host_algo_processing.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_host_algo_processing.h"
#include "vl53lb_host_algo_processing_version.h"
#include "vl53lb_host_algo_processing_errors.h"
#include "vl53lb_range_packet_mapper.h"
#include "vl53lb_config_mapper.h"
#include "vl53lb_nvm_calibration_mapper.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_maths.h"
#include "vl53lb_hap_common_init.h"
#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED
#include "vl53lb_timing_dither_max.h"
#endif

#include "vl53lb_hist_pipe_gen2.h"
#include "vl53lb_target_algo_processing.h"

static inline void _config_enables(struct vl53lb_hap_device_cfg *pcfg);

int32_t vl53lb_host_algo_processing_version(
		struct vl53lb_host_algo_processing_versions *pversion)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__VERSION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		return status;
	}

	pversion->hap_version.major = VL53LB_HOST_ALGO_PROCESSING_MAJOR;
	pversion->hap_version.minor = VL53LB_HOST_ALGO_PROCESSING_MINOR;
	pversion->hap_version.build = VL53LB_HOST_ALGO_PROCESSING_BUILD;
	pversion->hap_version.revision = VL53LB_HOST_ALGO_PROCESSING_REVISION;

	status = vl53lb_maths_get_version(&pversion->maths_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {

		VL53LB_HAP_LOGD(
			"Maths version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hap_common_get_version(&pversion->common_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {

		VL53LB_HAP_LOGD(
			"Common version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_range_packet_mapper_version(&pversion->rpm_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {

		VL53LB_HAP_LOGD(
			"RPM version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_config_mapper_version(&pversion->cm_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"Config Mapper version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_nvm_calibration_mapper_version(
			&pversion->nvm_mapper_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"NVM mapper version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}
#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED
	status = vl53lb_td_get_version(&pversion->tdither_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {

		VL53LB_HAP_LOGD(
			"TDither version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}
#endif

	status = vl53lb_hist_pipe_gen2_get_version(&pversion->hip_version);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {

		VL53LB_HAP_LOGD(
			"HIP version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_target_algo_processing_version(
						&pversion->tap_versions);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {

		VL53LB_HAP_LOGD(
			"TAP version failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}

int32_t vl53lb_host_algo_processing_init(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_results_data *presults)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__INIT,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (presults == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__INIT,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	memset(pdev, 0, sizeof(struct vl53lb_host_algo_processing_dev));
	memset(presults, 0, sizeof(struct vl53lb_results_data));

	pdev->hap_init = 0U;

	vl53lb_device_cfg_init(0, &pdev->input.cfg);

#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED
	status = vl53lb_td_set_defaults(&pdev->tdither_dev);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"TDither set defaults failed %d\n",
			status);
		vl53lb_hap_error_decode(status);
		return status;
	}
#endif

	status = vl53lb_hist_pipe_gen2_set_defaults(
			&pdev->input, &pdev->hip_algo_dev, NULL);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"HIP set defaults failed %d\n",
			status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_range_packet_mapper_set_defaults(&pdev->input);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"RPM set defaults failed %d\n",
			status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_target_algo_processing_init(&pdev->tap_algo_dev);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"TAP init failed %d\n",
			status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pdev->results_filter = pdev->tap_algo_dev.pop_preset;

	pdev->coverglass_transmission =
		VL53LB_HOST_ALGO_PROCESSING_COVERGLASS_PRESET;

	pdev->hap_init = 1U;

	return status;
}

int32_t vl53lb_host_algo_processing(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_results_data *presults,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (presults == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)2);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->hap_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->config_enables != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_INVALID_CONFIG,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	VL53LB_ASSIGN_RPM_STRUCT(
			&pdev->range_packet_mapper_dev, pbuff, buff_size);

	status = vl53lb_range_packet_mapper(
			&pdev->input, &pdev->range_packet_mapper_dev);

	VL53LB_ASSIGN_RPM_STRUCT_NULL(&pdev->range_packet_mapper_dev);

	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"Range packet mapper failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_main(
		&pdev->input, &pdev->hip_algo_dev, &pdev->hip_work, NULL);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"HIP main failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_target_algo_processing(
			&pdev->input, &pdev->tap_algo_dev, presults);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"Target algo processing failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}

int32_t vl53lb_host_algo_processing_nvm_calibration_mapper(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__NVM_CALIBRATION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__NVM_CALIBRATION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	VL53LB_ASSIGN_NVM_STRUCT(&pdev->nvm_mapper_dev, pbuff, buff_size);

	status = vl53lb_nvm_calibration_mapper(
			&pdev->input, &pdev->nvm_mapper_dev);

	VL53LB_ASSIGN_NVM_STRUCT_NULL(&pdev->nvm_mapper_dev);

	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"NVM Calibration Mapper failed %d\n", status);
		vl53lb_hap_error_decode(status);
	}
	return status;
}

int32_t vl53lb_host_algo_processing_config_mapper(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pdev->config_enables = 0U;

	VL53LB_ASSIGN_CM_STRUCT(&pdev->config_mapper_dev, pbuff, buff_size);

	status = vl53lb_config_mapper(&pdev->input, &pdev->config_mapper_dev);

	VL53LB_ASSIGN_CM_STRUCT_NULL(&pdev->config_mapper_dev);

	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Config Mapper failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_set_config(
				&pdev->input, &pdev->hip_algo_dev, NULL);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("HIP set config failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pdev->tap_algo_dev.pop_preset = pdev->results_filter;

	status = vl53lb_target_algo_processing_config(
				&pdev->input, &pdev->tap_algo_dev);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("TAP set config failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pdev->hip_algo_dev.refl_est.ip.coverglass_transmission =
						pdev->coverglass_transmission;

	_config_enables(&pdev->input.cfg);

	return status;
}

int32_t vl53lb_host_algo_processing_config_xtalk(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG_XTALK,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG_XTALK,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	VL53LB_ASSIGN_CM_STRUCT(&pdev->config_mapper_dev, pbuff, buff_size);

	status = vl53lb_config_mapper_xtalk_decode(
			&pdev->input, &pdev->config_mapper_dev);

	VL53LB_ASSIGN_CM_STRUCT_NULL(&pdev->config_mapper_dev);

	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("XTALK mapper failed %d\n", status);
		vl53lb_hap_error_decode(status);
	}
	return status;
}

int32_t vl53lb_host_algo_processing_config_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG_ENCODE,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG_ENCODE,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	VL53LB_ASSIGN_CM_STRUCT(&pdev->config_mapper_dev, pbuff, buff_size);

	status = vl53lb_config_mapper_encode(
		&pdev->input, &pdev->config_mapper_dev);

	VL53LB_ASSIGN_CM_STRUCT_NULL(&pdev->config_mapper_dev);

	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Config mapper encode failed: %d\n", status);
		vl53lb_hap_error_decode(status);
	} else {
		pdev->config_enables = 1U;
		VL53LB_HAP_LOGD(
			"Config encode successful, enables are valid\n");
	}

	return status;
}

#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED
int32_t vl53lb_host_algo_processing_timing(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_timing_dev *palgo)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__TIMING,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__TIMING,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_timing_dither_max(
		palgo->integration_time, &pdev->input, &pdev->tdither_dev);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"Timing Dither Max failed: integration time %d\n",
			palgo->integration_time);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pdev->input.cfg.timing.req_frame_rate = palgo->ranging_rate << 8;
	pdev->input.cfg.timing.req_tint = palgo->integration_time;
	pdev->input.cfg.vcsel_timing.tdither_max =
		(uint8_t)pdev->tdither_dev.op.vcsel_timing__tdither_max;
	palgo->tdither_max =
		(uint8_t)pdev->tdither_dev.op.vcsel_timing__tdither_max;

	return status;
}
#endif

static inline void _config_enables(struct vl53lb_hap_device_cfg *pcfg)
{
	if (pcfg->ui.sram_raw_hist_copy_en.spare_data_ctrl == 1) {
		pcfg->ui.sram_raw_hist_copy_en.spare_data_ctrl = 0;
		VL53LB_HAP_LOGI(
			"Corrected invalid spare data control disable\n");
	}

	if (pcfg->ui.sram_raw_hist_copy_en.ref_intensity_map_data_en == 1 ||
	    pcfg->ui.sram_raw_hist_copy_en.rtn_intensity_map_data_en == 1) {
		pcfg->ui.sram_raw_hist_copy_en.ref_intensity_map_data_en = 0;
		pcfg->ui.sram_raw_hist_copy_en.rtn_intensity_map_data_en = 0;
		VL53LB_HAP_LOGI(
			"Corrected invalid intensity map copy enables\n");
	}

	if (pcfg->ui.sram_raw_hist_copy_en.ref_histogram_bin_data_en == 0 ||
	    pcfg->ui.sram_raw_hist_copy_en.rtn_histogram_bin_data_en == 0) {
		pcfg->ui.sram_raw_hist_copy_en.ref_histogram_bin_data_en = 1;
		pcfg->ui.sram_raw_hist_copy_en.rtn_histogram_bin_data_en = 1;
		VL53LB_HAP_LOGI(
			"Corrected invalid histogram bin copy enables\n");
	}

	if (pcfg->ui.result_packet_enables.histo_meta_data == 0) {
		pcfg->ui.result_packet_enables.histo_meta_data = 1;
		VL53LB_HAP_LOGI(
			"Corrected invalid histogram metadata enable\n");
	}

	if (pcfg->ui.result_packet_enables.rng_meta_data == 0) {
		pcfg->ui.result_packet_enables.rng_meta_data = 1;
		VL53LB_HAP_LOGI("Corrected invalid range metadata enable\n");
	}

	if (pcfg->ui.result_packet_enables.rtn_hist_range == 0) {
		pcfg->ui.result_packet_enables.rtn_hist_range = 1;
		VL53LB_HAP_LOGI(
			"Corrected invalid return histogram range enable\n");
	}

	if (pcfg->ui.result_packet_enables.ref_hist_range == 0) {
		pcfg->ui.result_packet_enables.ref_hist_range = 1;
		VL53LB_HAP_LOGI(
			"Corrected invalid reference histogram range enable\n");
	}

	if (pcfg->ui.result_packet_enables.phase == 0) {
		pcfg->ui.result_packet_enables.phase = 1;
		VL53LB_HAP_LOGI("Corrected invalid phase enable\n");
	}

	if (pcfg->ui.result_packet_enables.sig_map == 1) {
		pcfg->ui.result_packet_enables.sig_map = 0;
		VL53LB_HAP_LOGI("Corrected invalid signal map disable\n");
	}
}

int32_t vl53lb_host_algo_processing_adaptive_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_adaptive_encode_buffer(&pdev->input,
							      pbuff,
							      buff_size);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Adaptive encode failed: %d\n", status);
		vl53lb_hap_error_decode(status);
	}

	return status;
}

int32_t vl53lb_host_algo_processing_adaptive_decode(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_adaptive_decode_buffer(pbuff,
							      buff_size,
							      &pdev->input);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Adaptive decode failed: %d\n", status);
		vl53lb_hap_error_decode(status);
	}

	return status;
}

int32_t vl53lb_host_algo_processing_calibration_adaptive(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_adaptive_init_buffer(&pdev->input,
							    pbuff,
							    buff_size);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Adaptive init failed: %d\n", status);
		vl53lb_hap_error_decode(status);
	}

	return status;
}
