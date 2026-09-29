/*******************************************************************************
* @file    vl53lb_host_algo_processing_calibration.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_host_algo_processing_calibration.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_host_algo_processing_errors.h"
#include "vl53lb_range_packet_mapper.h"
#include "vl53lb_hist_pipe_gen2.h"
#include "vl53lb_xtalk_cal_gen1.h"
#include "vl53lb_config_mapper.h"
#include "vl53lb_xc1_luts.h"

int32_t vl53lb_host_algo_processing_calibration_init(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_INIT,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_INIT,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->hap_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_INIT,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	memset(pcal,
	       0,
	       sizeof(struct vl53lb_host_algo_processing_calibration_data));
	memset(&pdev->hip_algo_dev, 0, sizeof(struct vl53lb_hip2_algo));

	pcal->cal_init = 0;

	status = vl53lb_hist_pipe_gen2_set_defaults(
			&pdev->input, &pdev->hip_algo_dev, &pcal->cal_data);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"HIP set defaults failed with status %d\n",
			status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pcal->rate_fractional_bits = 14U;
	pcal->rate_scaler = 6144U;
	pcal->rate_margin_mcps_per_spad = 0U;
	pcal->rate_max_mcps_per_spad = 4096U;
	pcal->rate_min_mcps_per_spad = 163U;
	pcal->min_valid_cal_samples = 32U;
	pcal->min_valid_mon_samples = 16U;
	pcal->values_set = 0U;
	pcal->data_enabled = ((uint32_t)VL53LB_XTALK_BUFFER_DATA_EN__RATE |
			      (uint32_t)VL53LB_XTALK_BUFFER_DATA_EN__MONITOR |
			      (uint32_t)VL53LB_XTALK_BUFFER_DATA_EN__SHAPE);
	pcal->cal_init = 1U;

	return status;
}

int32_t vl53lb_host_algo_processing_calibration_config(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->hap_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_CONFIG,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal->cal_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_CONFIG,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_set_config(
			&pdev->input, &pdev->hip_algo_dev, &pcal->cal_data);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Config Mapper failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_xc1_set_min_valid_samples(
			pcal->min_valid_cal_samples,
			pcal->min_valid_mon_samples,
			&pcal->cal_data);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"XC1 set min valid samples failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_xc1_set_xtalk_margin(
			pcal->rate_fractional_bits,
			pcal->rate_scaler,
			pcal->rate_margin_mcps_per_spad,
			pcal->rate_max_mcps_per_spad,
			pcal->rate_min_mcps_per_spad,
			&pcal->cal_data);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"XC1 set xtalk margin failed %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	pdev->hip_algo_dev.refl_est.ip.coverglass_transmission =
						pdev->coverglass_transmission;

	return status;
}

int32_t vl53lb_host_algo_processing_calibration(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)2);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->hap_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal->cal_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)1);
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
			"Range packet mapper failed with status %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_main(
			&pdev->input, &pdev->hip_algo_dev,
			&pdev->hip_work, &pcal->cal_data);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"HIP main failed with status %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}

int32_t vl53lb_host_algo_processing_calibration_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_ENCODE,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_ENCODE,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_ENCODE,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)2);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->hap_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_ENCODE,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal->cal_init != 1U) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_HAP_FUNC_ID__CALIBRATION_ENCODE,
				(uint8_t)VL53LB_HAP_NOT_INITIALISED,
				(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_hist_pipe_gen2_fini(
			&pdev->input, &pdev->hip_algo_dev, &pcal->cal_data);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Hist pipe gen2 fini failed: %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	VL53LB_ASSIGN_CM_STRUCT(&pdev->config_mapper_dev, pbuff, buff_size);

	status = vl53lb_config_mapper_xtalk_encode(
		&pdev->input, &pdev->config_mapper_dev);

	VL53LB_ASSIGN_CM_STRUCT_NULL(&pdev->config_mapper_dev);

	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD("Config mapper encode failed: %d\n", status);
		vl53lb_hap_error_decode(status);
	}
	return status;
}

int32_t vl53lb_host_algo_processing_characterization_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal,
		uint8_t *pbuff, uint32_t buff_size)
{
	int32_t status = VL53LB_HOST_ALGO_PROCESSING_NO_ERROR;

	if (pdev == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
			(uint8_t)VL53LB_HAP_FUNC_ID__CHARACTERIZATION_ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
			(uint8_t)VL53LB_HAP_FUNC_ID__CHARACTERIZATION_ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pbuff == NULL) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
			(uint8_t)VL53LB_HAP_FUNC_ID__CHARACTERIZATION_ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pdev->hap_init != 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
			(uint8_t)VL53LB_HAP_FUNC_ID__CHARACTERIZATION_ENCODE,
			(uint8_t)VL53LB_HAP_NOT_INITIALISED,
			(uint8_t)0);
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (pcal->cal_init != 1U) {
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_HOST_ALGO_PROCESSING_ID,
			(uint8_t)VL53LB_HAP_FUNC_ID__CHARACTERIZATION_ENCODE,
			(uint8_t)VL53LB_HAP_NOT_INITIALISED,
			(uint8_t)1);
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_xc1_char_data_encode_buffer(
			pcal->data_enabled, &pcal->cal_data, pbuff, buff_size);
	if (status < VL53LB_HOST_ALGO_PROCESSING_NO_ERROR) {
		VL53LB_HAP_LOGD(
			"characterization encode failed: %d\n", status);
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}
