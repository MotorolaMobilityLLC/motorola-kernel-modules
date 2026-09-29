/*******************************************************************************
* @file    vl53lb_xc1_mapper.c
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
#include "vl53lb_hap_common_utils.h"
#include "vl53lb_xc1_defs.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xc1_mapper.h"
#include "vl53lb_hap_platform_log.h"

uint32_t vl53lb_xc1_xtalk_rate_char_encode(
	struct  vl53lb_xc1_rate_char_t  *pstruct,
	uint8_t                         *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->distance_mode);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_rate_mcps);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_rate_mcps_per_spad);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_rate_fractional_bits);
	buff_count += 4U;

	vl53lb_hap_encode_int32(
		&p_buff[buff_count], pstruct->xtalk_silicon_temp_degc_start);
	buff_count += 4U;

	vl53lb_hap_encode_int32(
		&p_buff[buff_count], pstruct->xtalk_silicon_temp_degc_end);
	buff_count += 4U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_rate_char_decode(
	uint8_t                          *pbuff,
	struct   vl53lb_xc1_rate_char_t  *pstruct)
{
	uint32_t buff_count = 0;
	uint8_t *p_buff = pbuff;

	pstruct->distance_mode =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_rate_mcps =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_rate_mcps_per_spad =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_rate_fractional_bits =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_silicon_temp_degc_start =
		vl53lb_hap_decode_int32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_silicon_temp_degc_end =
		vl53lb_hap_decode_int32(&p_buff[buff_count]);
	buff_count += 4U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_shape_char_encode(
	struct   vl53lb_xc1_shape_char_t  *pstruct,
	uint8_t                           *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->shape_no_of_bins);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->shape_bin_width_mm);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->shape_median_phase);
	buff_count += 4U;

	for (i = 0U; i < VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS; i++) {
		vl53lb_hap_encode_uint32(
			&p_buff[buff_count], pstruct->shape_bin_data[i]);
		buff_count += 4U;
	}

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_shape_char_decode(
	uint8_t                          *pbuff,
	struct  vl53lb_xc1_shape_char_t  *pstruct)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	pstruct->shape_no_of_bins =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->shape_bin_width_mm =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->shape_median_phase =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	for (i = 0U; i < VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS; i++) {
		pstruct->shape_bin_data[i] =
			vl53lb_hap_decode_uint32(&p_buff[buff_count]);
		buff_count += 4U;
	}

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_mon_char_encode(
	struct  vl53lb_xc1_mon_char_t   *pstruct,
	uint8_t                         *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->distance_mode);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->no_of_samples);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_mon_mcps_per_spad_min);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_mon_mcps_per_spad_mean);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_mon_mcps_per_spad_max);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_mon_mcps_per_spad_stddev);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_mon_mcps_per_spad_sigma_mean);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->xtalk_mon_fractional_bits);
	buff_count += 4U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_mon_char_decode(
	uint8_t                          *pbuff,
	struct   vl53lb_xc1_mon_char_t   *pstruct)
{
	uint32_t buff_count = 0;
	uint8_t *p_buff = pbuff;

	pstruct->distance_mode =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->no_of_samples =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_mon_mcps_per_spad_min =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_mon_mcps_per_spad_mean =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_mon_mcps_per_spad_max =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_mon_mcps_per_spad_stddev =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_mon_mcps_per_spad_sigma_mean =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_mon_fractional_bits =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_rate_cal_encode(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_rate  *pstruct,
	uint8_t                                      *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->mcps_per_spad_max);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->mcps_per_spad_min);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->mcps_per_spad_default);
	buff_count += 4U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->mcps_frac_bits);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->silicon_temp_degc);
	buff_count += 1U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_rate_cal_decode(
	uint8_t                                       *pbuff,
	struct   vl53lb_hap_hist_pipe_cal_xtalk_rate  *pstruct)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	pstruct->mcps_per_spad_max =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->mcps_per_spad_min =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->mcps_per_spad_default =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->mcps_frac_bits =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->silicon_temp_degc =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_shape_cal_encode(
	struct   vl53lb_hap_hist_pipe_cal_xtalk_shape  *pstruct,
	uint8_t                                        *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	for (i = 0U; i < VL53LB_DEF__SHAPE_LUT_SIZE; i++) {
		vl53lb_hap_encode_uint8(
			&p_buff[buff_count], pstruct->lut_data[i]);
		buff_count += 1U;
	}

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE; i++) {
		vl53lb_hap_encode_uint16(
			&p_buff[buff_count], pstruct->leaky_init[i]);
		buff_count += 2U;
	}

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_COEFF_SIZE; i++) {
		vl53lb_hap_encode_uint8(
			&p_buff[buff_count], pstruct->leaky_coeff[i]);
		buff_count += 1U;
	}

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->lut_size);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->lut_median_bin);
	buff_count += 1U;

	return buff_count;
}

uint32_t vl53lb_xc1_xtalk_shape_cal_decode(
	uint8_t                                        *pbuff,
	struct   vl53lb_hap_hist_pipe_cal_xtalk_shape  *pstruct)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	for (i = 0U; i < VL53LB_DEF__SHAPE_LUT_SIZE; i++) {
		pstruct->lut_data[i] =
			vl53lb_hap_decode_uint8(&p_buff[buff_count]);
		buff_count += 1U;
	}

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE; i++) {
		pstruct->leaky_init[i] =
			vl53lb_hap_decode_uint16(&p_buff[buff_count]);
		buff_count += 2U;
	}

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_COEFF_SIZE; i++) {
		pstruct->leaky_coeff[i] =
			vl53lb_hap_decode_uint8(&p_buff[buff_count]);
		buff_count += 1U;
	}

	pstruct->lut_size =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->lut_median_bin =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}
