/*******************************************************************************
* @file    vl53lb_rpm.c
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

#include "vl53lb_rpm.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_utils.h"
#include "vl53lb_hap_platform_log.h"
#include "vl53lb_rpm_range_sizes.h"

static inline uint32_t _decode_ref_hist_bin(
	struct vl53lb_hap_hist_data *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_rtn_hist_bin(
	struct vl53lb_hap_hist_data *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_hist_ref_crc(
	struct vl53lb_hap_ref_hist_crc *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_hist_rtn_crc(
	struct vl53lb_hap_rtn_hist_crc *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_hist_meta(
	struct vl53lb_hap_hist_meta_data *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_rng_meta(
	struct vl53lb_hap_rng_meta_data *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_rtn_hist_range(
	struct vl53lb_hap_hist_channel_data *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_ref_hist_range(
	struct vl53lb_hap_hist_channel_data *pstruct, uint8_t *pbuff);
static inline uint32_t _decode_phase(
	struct vl53lb_hap_phase_data *pstruct, uint8_t *pbuff);

uint32_t vl53lb_decode_range_packet(
	struct vl53lb_hap_device_results *presults,
	struct vl53lb_rpm_dev *palgo)
{
	uint32_t index = 0U;
	uint8_t *pbuff = palgo->pbuffer;

	VL53LB_HAP_LOGD("Decode vl53lb_hap_ref_hist_bin_events\n");
	index += _decode_ref_hist_bin(
			&presults->ref_hist, &pbuff[index]);

	VL53LB_HAP_LOGD("Decode vl53lb_hap_rtn_hist_bin_events\n");
	index += _decode_rtn_hist_bin(
			&presults->rtn_hist, &pbuff[index]);

	index += VL53LB_RPM_HIST_INT_CRC_SZ;

	index += VL53LB_RPM_HIST_INT_CRC_SZ;

	VL53LB_HAP_LOGD("Decode vl53lb_hap_hist_ref_crc\n");
	index += _decode_hist_ref_crc(
			&presults->histo_ref_crc, &pbuff[index]);

	VL53LB_HAP_LOGD("Decode vl53lb_hap_hist_rtn_crc\n");
	index += _decode_hist_rtn_crc(
			&presults->histo_rtn_crc, &pbuff[index]);

	VL53LB_HAP_LOGD("Decode vl53lb_hap_hist_meta_data\n");
	index += _decode_hist_meta(&presults->hist_meta, &pbuff[index]);

	VL53LB_HAP_LOGD("Decode vl53lb_hap_rng_meta_data\n");
	index += _decode_rng_meta(&presults->rng_meta, &pbuff[index]);

	VL53LB_HAP_LOGD("Decode vl53lb_hap_rtn_hist_range_data\n");

	index += _decode_rtn_hist_range(
			&presults->rtn_hist.channel, &pbuff[index]);

	presults->rtn_hist.channel.hist__stream_count =
		presults->rng_meta.stream_count;
	presults->rtn_hist.channel.hist__silicon_temp_degc =
		presults->rng_meta.silicon_temperature_degc_end;

	VL53LB_HAP_LOGD("Decode vl53lb_hap_ref_hist_range_data\n");

	index += _decode_ref_hist_range(
			&presults->ref_hist.channel, &pbuff[index]);

	presults->ref_hist.channel.hist__stream_count =
		presults->rng_meta.stream_count;
	presults->ref_hist.channel.hist__silicon_temp_degc =
		presults->rng_meta.silicon_temperature_degc_end;

	if (palgo->result_packet_enables.phase) {
		VL53LB_HAP_LOGD("Decode vl53lb_hap_phase_data\n");
		index += _decode_phase(&presults->phase, &pbuff[index]);
	}

	return index;
}

static inline uint32_t _decode_ref_hist_bin(
	struct vl53lb_hap_hist_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	pstruct->events.hist__amb_window_events =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	for (i = 0U; i < VL53LB_DEF__REF_HIST_MAX_BINS; i++) {
		pstruct->events.hist__bin_events[i] =
			vl53lb_hap_decode_uint24(&p_buff[buff_count]);
		buff_count += 3U;
	}

	return buff_count;
}

static inline uint32_t _decode_rtn_hist_bin(
	struct vl53lb_hap_hist_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	pstruct->events.hist__amb_window_events =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	for (i = 0U; i < VL53LB_DEF__RTN_HIST_MAX_BINS; i++) {
		pstruct->events.hist__bin_events[i] =
			vl53lb_hap_decode_uint24(&p_buff[buff_count]);
		buff_count += 3U;
	}

	return buff_count;
}

static inline uint32_t _decode_hist_ref_crc(
	struct vl53lb_hap_ref_hist_crc *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
#ifdef VL53LB_ENABLE_CRC_DEBUG
	uint8_t *p_buff = pbuff;

	pstruct->histo_ref_crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#else
	(void)pstruct;
	(void)pbuff;
#endif

	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_hist_rtn_crc(
	struct vl53lb_hap_rtn_hist_crc *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
#ifdef VL53LB_ENABLE_CRC_DEBUG
	uint8_t *p_buff = pbuff;

	pstruct->histo_rtn_crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#else
	(void)pstruct;
	(void)pbuff;
#endif

	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_hist_meta(
	struct vl53lb_hap_hist_meta_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	pstruct->bin_width_mm =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->bin_duration_us =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->amb_duration_us =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->rng_duration_us =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->pk_duration_us =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->amb_events_per_bin_scaler =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

#ifdef VL53LB_ENABLE_CRC_DEBUG
	pstruct->histo_meta_data_crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#endif

	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_rng_meta(
	struct vl53lb_hap_rng_meta_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	pstruct->status.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->error_code =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->warn_code =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->stream_count =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->time_stamp_start =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->time_stamp_end =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->time_stamp_freq =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->silicon_temperature_degc_start =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->silicon_temperature_degc_end =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

#ifdef VL53LB_ENABLE_CRC_DEBUG
	pstruct->rng_meta_data_crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#endif

	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_rtn_hist_range(
	struct vl53lb_hap_hist_channel_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	buff_count = 17U;
	pstruct->hist__effective_spad_count =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	buff_count += 1U;

#ifdef VL53LB_ENABLE_CRC_DEBUG
	prange->rtn_hist_range_crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#endif

	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_ref_hist_range(
	struct vl53lb_hap_hist_channel_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	buff_count = 12U;
	pstruct->hist__effective_spad_count =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

#ifdef VL53LB_ENABLE_CRC_DEBUG
	prange->ref_hist_range_crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#endif

	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_phase(
	struct vl53lb_hap_phase_data *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	pstruct->rtn_median_phase =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->rtn_min_phase =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->ref_median_phase =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->ref_min_phase =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

#ifdef VL53LB_ENABLE_CRC_DEBUG
	pstruct->phase__crc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
#endif

	buff_count += 1U;

	return buff_count;
}
