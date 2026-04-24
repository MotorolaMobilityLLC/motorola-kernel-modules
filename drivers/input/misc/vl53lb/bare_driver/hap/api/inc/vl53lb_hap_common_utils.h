/*******************************************************************************
* @file    vl53lb_hap_common_utils.h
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

#ifndef __VL53LB_HAP_COMMON_UTILS_H__
#define __VL53LB_HAP_COMMON_UTILS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C"
{
#endif

static inline int32_t vl53lb_hap_decode_int32(const uint8_t *p_buff)
{

	uint32_t value =
		((uint32_t)p_buff[3] << 24U) | ((uint32_t)p_buff[2] << 16U) |
		((uint32_t)p_buff[1] << 8U) | (uint32_t)p_buff[0];

	return (int32_t)value;
}

static inline uint32_t vl53lb_hap_decode_uint32(const uint8_t *p_buff)
{
	return ((uint32_t)p_buff[3] << 24U) | ((uint32_t)p_buff[2] << 16U) |
		((uint32_t)p_buff[1] << 8U) | ((uint32_t)p_buff[0]);
}

static inline int8_t vl53lb_hap_decode_int8(const uint8_t *p_buff)
{
	return (int8_t)p_buff[0];
}

static inline uint8_t vl53lb_hap_decode_uint8(const uint8_t *p_buff)
{
	return (uint8_t)p_buff[0];
}

static inline int16_t vl53lb_hap_decode_int16(const uint8_t *p_buff)
{

	uint16_t value = ((uint16_t)p_buff[1] << 8U) | (uint16_t)p_buff[0];

	return (int16_t)value;
}

static inline uint16_t vl53lb_hap_decode_uint16(const uint8_t *p_buff)
{
	return ((uint16_t)p_buff[1] << 8U) | ((uint16_t)p_buff[0]);
}

static inline int32_t vl53lb_hap_decode_int24(const uint8_t *p_buff)
{

	uint32_t value =
		((uint32_t)p_buff[2] << 16U) | ((uint32_t)p_buff[1] << 8U) |
		(uint32_t)p_buff[0];

	if ((value & 0x00800000UL) != 0U) {
		value |= 0xFF000000UL;
		value |= 0U;

	}
	return (int32_t)value;
}

static inline uint32_t vl53lb_hap_decode_uint24(const uint8_t *p_buff)
{
	return ((uint32_t)p_buff[2] << 16) | ((uint32_t)p_buff[1] << 8) |
		((uint32_t)p_buff[0]);
}

static inline void vl53lb_hap_encode_int8(uint8_t *p_buff, int8_t value)
{
	p_buff[0] = (uint8_t)value;
}

static inline void vl53lb_hap_encode_uint8(uint8_t *p_buff, uint8_t value)
{
	p_buff[0] = value;
}

static inline void vl53lb_hap_encode_int16(uint8_t *p_buff, int16_t value)
{

	uint16_t uvalue = (uint16_t)value;

	p_buff[0] = (uint8_t)(uvalue & 0xFFU);
	p_buff[1] = (uint8_t)((uvalue >> 8U) & 0xFFU);
}

static inline void vl53lb_hap_encode_uint16(uint8_t *p_buff, uint16_t value)
{
	p_buff[0] = (uint8_t)(value & 0xFFU);
	p_buff[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static inline void vl53lb_hap_encode_int32(uint8_t *p_buff, int32_t value)
{

	uint32_t uvalue = (uint32_t)value;

	p_buff[0] = (uint8_t)(uvalue & 0xFFU);
	p_buff[1] = (uint8_t)((uvalue >> 8U) & 0xFFU);
	p_buff[2] = (uint8_t)((uvalue >> 16U) & 0xFFU);
	p_buff[3] = (uint8_t)((uvalue >> 24U) & 0xFFU);
}

static inline void vl53lb_hap_encode_uint32(uint8_t *p_buff, uint32_t value)
{
	p_buff[0] = (uint8_t)(value & 0xFFU);
	p_buff[1] = (uint8_t)((value >> 8U) & 0xFFU);
	p_buff[2] = (uint8_t)((value >> 16U) & 0xFFU);
	p_buff[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif
