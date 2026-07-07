/*******************************************************************************
* @file    vl53lb_hip2_mapper.c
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
#include "vl53lb_hap_common_utils.h"

#include "vl53lb_hip2_defs.h"
#include "vl53lb_hip2_errors.h"
#include "vl53lb_hip2_mapper.h"

uint32_t vl53lb_hap_rng_xtalk_data_encode(
	struct  vl53lb_hap_rng_xtalk_data  *pstruct,
	uint8_t                            *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_monitor_mcps_per_spad);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_monitor_mcps_per_spad_sigma);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_monitor_mcps_per_spad_scaled);
	buff_count += 4U;

	vl53lb_hap_encode_int32(
		&p_buff[buff_count], pstruct->xtalk_monitor_location);
	buff_count += 4U;

	vl53lb_hap_encode_int32(
		&p_buff[buff_count], pstruct->xtalk_monitor_status);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_monitor_change_flag);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_adaptive_mcps_per_spad);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_adaptive_use_default);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_applied_mcps_per_spad);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_rate_fractional_bits);
	buff_count += 4U;

	return buff_count;
}

uint32_t vl53lb_hap_rng_xtalk_data_decode(
	uint8_t                             *pbuff,
	struct   vl53lb_hap_rng_xtalk_data  *pstruct)
{
	uint32_t buff_count = 0;
	uint8_t *p_buff = pbuff;

	pstruct->xtalk_monitor_mcps_per_spad =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_mcps_per_spad_sigma =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_mcps_per_spad_scaled =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_location =
		vl53lb_hap_decode_int32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_status =
		vl53lb_hap_decode_int32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_change_flag =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_adaptive_mcps_per_spad =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_adaptive_use_default =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_applied_mcps_per_spad =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_rate_fractional_bits =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	return buff_count;
}
