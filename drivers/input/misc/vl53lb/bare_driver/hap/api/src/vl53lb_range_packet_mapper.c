/*******************************************************************************
* @file    vl53lb_range_packet_mapper.c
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

#include "vl53lb_range_packet_mapper.h"
#include "vl53lb_rpm_errors.h"
#include "vl53lb_rpm.h"
#include "vl53lb_rpm_version.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_rpm_range_sizes.h"
#include "vl53lb_hap_common_luts.h"

static uint32_t _expected_data_size(void);

int32_t vl53lb_range_packet_mapper_version(struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_RPM_NO_ERROR;

	if (pversion == NULL) {
		VL53LB_HAP_LOGD("Version pointer is NULL\n");
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
				(uint8_t)VL53LB_RPM_FUNC_ID__VERSION,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_RANGE_PACKET_MAPPER_MAJOR;
	pversion->minor = VL53LB_RANGE_PACKET_MAPPER_MINOR;
	pversion->build = VL53LB_RANGE_PACKET_MAPPER_BUILD;
	pversion->revision = VL53LB_RANGE_PACKET_MAPPER_REVISION;

	return status;
}

int32_t vl53lb_range_packet_mapper_set_defaults(
		struct vl53lb_hap_algo_input *pdevice)
{
	int32_t status = VL53LB_RPM_NO_ERROR;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice pointer is NULL\n");
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
				(uint8_t)VL53LB_RPM_FUNC_ID__SET_DEFAULTS,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		return status;
	}

	pdevice->results.rtn_hist.channel.hist__no_of_bins =
				VL53LB_DEF__RTN_HIST_MAX_BINS;
	pdevice->results.rtn_hist.channel.hist__zone_id = 0;
	pdevice->results.rtn_hist.channel.hist__type =
				VL53LB_HIST_TYPE__RTN_ARRAY;
	pdevice->results.ref_hist.channel.hist__no_of_bins =
				VL53LB_DEF__REF_HIST_MAX_BINS;
	pdevice->results.ref_hist.channel.hist__zone_id = 255;
	pdevice->results.ref_hist.channel.hist__type =
				VL53LB_HIST_TYPE__REF_ARRAY;

	return status;
}

int32_t vl53lb_range_packet_mapper(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_rpm_dev *palgo)
{
	int32_t status = VL53LB_RPM_NO_ERROR;
	uint32_t data_size = 0U;
	uint32_t expected_data_size = 0U;

	if (pdevice == NULL) {
		VL53LB_HAP_LOGD("pdevice pointer is NULL\n");
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
				(uint8_t)VL53LB_RPM_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)0);
		return status;
	}

	if (palgo == NULL) {
		VL53LB_HAP_LOGD("palgo pointer is NULL\n");
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
				(uint8_t)VL53LB_RPM_FUNC_ID__MAIN,
				(uint8_t)VL53LB_HAP_NULL_PTR,
				(uint8_t)1);
		return status;
	}

	if (palgo->pbuffer == NULL) {
		VL53LB_HAP_LOGD("Buffer pointer is NULL\n");
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
			(uint8_t)VL53LB_RPM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (palgo->result_packet_enables.bytes == 0U) {
		VL53LB_HAP_LOGD("Setting default result packet enables\n");
		palgo->result_packet_enables.bytes =
			pdevice->cfg.ui.result_packet_enables.bytes;
	}
	if (palgo->sram_raw_hist_copy_en.bytes == 0U) {
		VL53LB_HAP_LOGD("Setting default SRAM raw histogram enables\n");
		palgo->sram_raw_hist_copy_en.bytes =
			pdevice->cfg.ui.sram_raw_hist_copy_en.bytes;
	}

	expected_data_size = _expected_data_size();

	if (palgo->buffer_size != expected_data_size) {
		VL53LB_HAP_LOGE(
			"Buffer size invalid - Expected: %u Actual: %u\n",
			expected_data_size, palgo->buffer_size);
		status = vl53lb_hap_error_handler(
			(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
			(uint8_t)VL53LB_RPM_FUNC_ID__MAIN,
			(uint8_t)VL53LB_RPM_INVALID_DATA_SIZE,
			(uint8_t)0);
		return status;
	}

	data_size = vl53lb_decode_range_packet(&pdevice->results, palgo);
	if (expected_data_size != data_size) {
		VL53LB_HAP_LOGE(
			"Data size invalid - Expected: %u Actual: %u\n",
			expected_data_size, data_size);
		status = vl53lb_hap_error_handler(
				(uint8_t)VL53LB_RANGE_PACKET_MAPPER_ID,
				(uint8_t)VL53LB_RPM_FUNC_ID__MAIN,
				(uint8_t)VL53LB_RPM_INVALID_DATA_SIZE,
				(uint8_t)1);
	}

	return status;
}

static uint32_t _expected_data_size(void)
{
	uint32_t data_size = 0U;

	data_size += VL53LB_RPM_REF_HIST_EVENTS_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_RTN_HIST_EVENTS_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_HIST_INT_CRC_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_HIST_INT_CRC_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_HIST_CRC_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_HIST_CRC_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_HIST_META_DATA_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_RNG_META_DATA_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_RTN_HIST_RANGE_DATA_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_REF_HIST_RANGE_DATA_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	data_size += VL53LB_RPM_PHASE_DATA_SZ;
	VL53LB_HAP_LOGD("Current size: %u\n", data_size);

	VL53LB_HAP_LOGI("Total data_size: %u\n", data_size);

	return data_size;
}
