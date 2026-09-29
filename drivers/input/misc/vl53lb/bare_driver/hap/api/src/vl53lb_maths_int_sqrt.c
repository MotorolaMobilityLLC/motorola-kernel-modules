/*******************************************************************************
* @file    vl53lb_maths_int_sqrt.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_maths_int_sqrt.h"
#include "vl53lb_hap_platform_log.h"

uint32_t vl53lb_integer_sqrt(const uint32_t num)
{

	uint32_t  res = 0;
	uint32_t  bit = (uint32_t)1U << 30U;
	uint32_t  remaining = num;

	while (bit > remaining) {
		bit >>= 2U;
		VL53LB_HAP_LOGD(
			"bit %u > num %u, shifting bit down\n", bit, remaining);
	}

	while (bit != 0U) {
		if (remaining >= (res + bit)) {
			remaining -= (res + bit);
			res = (res >> 1U) + bit;
			VL53LB_HAP_LOGD(
				"num %u >= res %u + bit %u, updating res\n",
				remaining, res, bit);
		} else {
			res >>= 1U;
			VL53LB_HAP_LOGD(
				"num %u < res %u + bit %u, shifting res down\n",
				remaining, res, bit);
		}
		bit >>= 2U;
	}
	return res;
}

uint64_t vl53lb_integer_sqrt_64(const uint64_t num)
{

	uint64_t  res = 0;
	uint64_t  bit = (uint64_t)1U << 62U;
	uint64_t  remaining = num;

	while (bit > remaining) {
		bit >>= 2U;
		VL53LB_HAP_LOGD(
			"bit %llu > num %llu, shifting bit down\n", bit, remaining);
	}

	while (bit != 0U) {
		if (remaining >= (res + bit)) {
			remaining -= (res + bit);
			res = (res >> 1U) + bit;
			VL53LB_HAP_LOGD(
				"num %llu >= res %llu + bit %llu, updating res\n",
				remaining, res, bit);
		} else {
			res >>= 1U;
			VL53LB_HAP_LOGD(
				"num %llu < res %llu + bit %llu, shifting res down\n",
				remaining, res, bit);
		}
		bit >>= 2U;
	}
	return res;
}
