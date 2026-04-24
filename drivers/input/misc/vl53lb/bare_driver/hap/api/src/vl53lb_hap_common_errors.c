/*******************************************************************************
* @file    vl53lb_hap_common_errors.c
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

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_platform_log.h"

int32_t vl53lb_hap_error_handler(uint8_t algo_id, uint8_t func_id,
				 uint8_t error_code, uint8_t value)
{
	int32_t error = (int32_t)0x80000000;

	error |= (int32_t)((0x7FU & algo_id) << 24U);
	error |= (int32_t)((0xFFU & func_id) << 16U);
	error |= (int32_t)((0xFFU & error_code) << 8U);
	error |= (int32_t)((0xFFU & value));

	return error;
}

void vl53lb_hap_error_decode(int32_t error)
{
#ifndef VL53LB_HAP_TEST_LOG_ENABLE
	(void)error;
#endif
	VL53LB_HAP_LOGE("Module: %u Function: %u Error: %u Value: %u\n",
		(uint32_t)((((uint32_t)error) >> 24U) & 0x7FU),
		(uint32_t)((((uint32_t)error) >> 16U) & 0xFFU),
		(uint32_t)((((uint32_t)error) >> 8U) & 0xFFU),
		(uint32_t)((uint32_t)error & 0xFFU));
}
