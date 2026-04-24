/*******************************************************************************
* @file    vl53lb_config_mapper.c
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

#include "vl53lb_config_mapper.h"
#include "vl53lb_cm_errors.h"
#include "vl53lb_cm.h"
#include "vl53lb_cm_version.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_config_mapper_version(struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_CM_NO_ERROR;

	if (pversion == NULL) {
		VL53LB_HAP_LOGD("pversion is NULL\n");
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_CONFIG_MAPPER_ID,
				(uint8_t)VL53LB_CM_FUNC_ID__VERSION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0U);
		return status;
	}

	pversion->major = VL53LB_CONFIG_MAPPER_MAJOR;
	pversion->minor = VL53LB_CONFIG_MAPPER_MINOR;
	pversion->build = VL53LB_CONFIG_MAPPER_BUILD;
	pversion->revision = VL53LB_CONFIG_MAPPER_REVISION;

	return status;
}

int32_t vl53lb_config_mapper(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo)
{
	int32_t status = VL53LB_CM_NO_ERROR;
	uint32_t data_size = 0U;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0U);
		return status;
	}

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo->pbuffer == NULL) {
		VL53LB_HAP_LOGD("palgo->pbuffer is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (palgo->buffer_size != VL53LB_EXPECTED_CONFIG_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_CONFIG_BUFFER_SIZE, palgo->buffer_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)palgo->buffer_size);
		return status;
	}

	data_size = vl53lb_decode_config(&pdevice->cfg, palgo);
	if (data_size != VL53LB_EXPECTED_CONFIG_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"Data size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_CONFIG_BUFFER_SIZE, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)data_size);
		return status;
	}

	return status;
}

int32_t vl53lb_config_mapper_encode(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo)
{
	int32_t status = VL53LB_CM_NO_ERROR;
	uint32_t data_size = 0U;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0U);
		return status;
	}

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo->pbuffer == NULL) {
		VL53LB_HAP_LOGD("palgo->pbuffer is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (palgo->buffer_size != VL53LB_EXPECTED_CONFIG_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_CONFIG_BUFFER_SIZE, palgo->buffer_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__ENCODE,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)palgo->buffer_size);
		return status;
	}

	data_size = vl53lb_encode_config(&pdevice->cfg, palgo);
	if (data_size != VL53LB_EXPECTED_CONFIG_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"data size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_CONFIG_BUFFER_SIZE, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__ENCODE,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)data_size);
	}

	return status;
}

int32_t vl53lb_config_mapper_xtalk_encode(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo)
{
	int32_t status = VL53LB_CM_NO_ERROR;
	uint32_t data_size = 0U;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0U);
		return status;
	}

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo->pbuffer == NULL) {
		VL53LB_HAP_LOGD("palgo->pbuffer is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_ENCODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (palgo->buffer_size != VL53LB_EXPECTED_XTALK_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_XTALK_BUFFER_SIZE, palgo->buffer_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_ENCODE,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)palgo->buffer_size);
		return status;
	}

	data_size = vl53lb_encode_xtalk(&pdevice->cfg, palgo);
	if (data_size != VL53LB_EXPECTED_XTALK_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"data size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_XTALK_BUFFER_SIZE, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_ENCODE,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)data_size);
	}

	return status;
}

int32_t vl53lb_config_mapper_xtalk_decode(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo)
{
	int32_t status = VL53LB_CM_NO_ERROR;
	uint32_t data_size = 0U;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_DECODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0U);
		return status;
	}

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_DECODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1U);
		return status;
	}

	if (palgo->pbuffer == NULL) {
		VL53LB_HAP_LOGD("palgo->pbuffer is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_DECODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2U);
		return status;
	}

	if (palgo->buffer_size != VL53LB_EXPECTED_XTALK_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_XTALK_BUFFER_SIZE, palgo->buffer_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_DECODE,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)palgo->buffer_size);
		return status;
	}

	data_size = vl53lb_decode_xtalk(&pdevice->cfg, palgo);
	if (data_size != VL53LB_EXPECTED_XTALK_BUFFER_SIZE) {
		VL53LB_HAP_LOGE(
			"Data size invalid - Expected: %u Actual: %u\n",
			VL53LB_EXPECTED_XTALK_BUFFER_SIZE, data_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_CONFIG_MAPPER_ID,
			(uint8_t)VL53LB_CM_FUNC_ID__XTALK_DECODE,
			(uint8_t)VL53LB_CM_INVALID_DATA_SIZE,
			(uint8_t)data_size);
	}

	return status;
}
