/*******************************************************************************
* @file    vl53lb_target_algo_processing.c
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

#include "vl53lb_target_algo_processing.h"
#include "vl53lb_target_algo_processing_version.h"
#include "vl53lb_target_algo_processing_errors.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_median_system_dmax.h"
#include "vl53lb_populate_results.h"
#include "vl53lb_confidence_target_filter.h"

int32_t vl53lb_target_algo_processing_version(
		struct vl53lb_target_algo_processing_versions *pversion)
{
	int32_t status = VL53LB_TAP_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__VERSION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		return status;
	}

	pversion->tap_version.major = VL53LB_TARGET_ALGO_PROCESSING_MAJOR;
	pversion->tap_version.minor = VL53LB_TARGET_ALGO_PROCESSING_MINOR;
	pversion->tap_version.build = VL53LB_TARGET_ALGO_PROCESSING_BUILD;
	pversion->tap_version.revision = VL53LB_TARGET_ALGO_PROCESSING_REVISION;

	status = vl53lb_med_dmax_get_version(&pversion->dmax_version);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Median system dmax get version failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_populate_results_get_version(
					&pversion->pop_results_version);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Populate results get version failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_confidence_target_filter_get_version(
					&pversion->ctf_version);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE(
			"Confidence target filter get version failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}

int32_t vl53lb_target_algo_processing_init(
		struct vl53lb_target_algo_processing_dev *palgo)
{
	int32_t status = VL53LB_TAP_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__INIT,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		return status;
	}

	status = vl53lb_med_dmax_set_defaults(&palgo->dmax_dev);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Median system dmax set defaults failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_populate_results_set_defaults(&palgo->pop_results_dev);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Populate results set defaults failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	palgo->pop_preset = palgo->pop_results_dev.preset;

	status = vl53lb_confidence_target_filter_set_defaults(&palgo->ctf_dev);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE(
			"Confidence target filter set defaults failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}

int32_t vl53lb_target_algo_processing_config(
		struct vl53lb_hap_algo_input *pdevice,
		struct vl53lb_target_algo_processing_dev *palgo)
{
	int32_t status = VL53LB_TAP_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		VL53LB_HAP_LOGE("Device pointer is null\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__CONFIG,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		VL53LB_HAP_LOGE("Algo device pointer is null\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_confidence_target_filter_set_config(
						&palgo->ctf_dev, pdevice);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Confidence target filter set config failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_populate_results_set_preset(
				&palgo->pop_results_dev, palgo->pop_preset);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Populate results set preset failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}

int32_t vl53lb_target_algo_processing(
		struct vl53lb_hap_algo_input *pdevice,
		struct vl53lb_target_algo_processing_dev *palgo,
		struct vl53lb_results_data *presults)
{
	int32_t status = VL53LB_TAP_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		VL53LB_HAP_LOGE("Device pointer is null\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		VL53LB_HAP_LOGE("Algo device pointer is null\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	if (presults == NULL) {
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_TARGET_ALGO_PROCESSING_ID,
				(uint8_t)VL53LB_TAP_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)2);
		VL53LB_HAP_LOGE("Results pointer is null\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_median_system_dmax(pdevice, &palgo->dmax_dev);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Median system dmax failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	presults->channel.system_dmax = palgo->dmax_dev.op.system_dmax_mm;

	status = vl53lb_confidence_target_filter(pdevice, &palgo->ctf_dev);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Confidence target filter failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	status = vl53lb_populate_results(
				pdevice, &palgo->pop_results_dev, presults);
	if (status < VL53LB_TAP_NO_ERROR) {
		VL53LB_HAP_LOGE("Populate results failed\n");
		vl53lb_hap_error_decode(status);
		return status;
	}

	return status;
}
