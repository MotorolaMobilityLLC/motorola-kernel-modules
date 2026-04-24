/*******************************************************************************
* @file    vl53lb_xc1_maths.c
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

#include "vl53lb_maths.h"
#include "vl53lb_maths_limits.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_xc1_errors.h"
#include "vl53lb_xc1_defs.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xc1_maths_defs.h"
#include "vl53lb_xc1_maths.h"
#include "vl53lb_hap_platform_log.h"

static const int32_t lut_lin_data[VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE] = VL53LB_DEF__XC1_MATHS_LN_LUT_LIN_DATA;
static const int32_t lut_log_data[VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE] = VL53LB_DEF__XC1_MATHS_LN_LUT_LOG_DATA;

uint32_t vl53lb_xc1_maths_div_and_clip_u32(
	uint32_t   ip_value,
	uint32_t   ip_divisor,
	uint32_t   upper_clip)
{

	uint32_t  op_value = ip_value;

	if (ip_divisor > 0U) {

		op_value += (ip_divisor >> 1U);

		op_value /= ip_divisor;

		if (op_value > upper_clip) {
			op_value = upper_clip;
			VL53LB_HAP_LOGD("Clipping to upper bound\n");
		}
	}

	return op_value;
}

int32_t vl53lb_xc1_maths_div_and_clip_s32(
	int32_t   ip_value,
	int32_t   ip_divisor,
	int32_t   lower_clip,
	int32_t   upper_clip)
{

	int32_t op_value = ip_value;

	if (ip_divisor > 0) {

		if (op_value >= 0)  {
			op_value += (ip_divisor / 2);
			VL53LB_HAP_LOGD("Rounding up positive\n");
		} else {
			op_value -= (ip_divisor / 2);
			VL53LB_HAP_LOGD("Rounding down negative\n");
		}

		op_value /= ip_divisor;

		if (op_value < lower_clip) {
			op_value = lower_clip;
			VL53LB_HAP_LOGD("Clipping to lower bound\n");
		}
		if (op_value > upper_clip) {
			op_value = upper_clip;
			VL53LB_HAP_LOGD("Clipping to upper bound\n");
		}
	}

	return op_value;
}

uint64_t vl53lb_xc1_maths_div_and_clip_u64(
	uint64_t   ip_value,
	uint64_t   ip_divisor,
	uint64_t   upper_clip)
{

	uint64_t  op_value = ip_value;

	if (ip_divisor > 0U) {

		op_value += (ip_divisor >> 1U);

		op_value = VL53LB_DIV_64D64_64(op_value, ip_divisor);

		if (op_value > upper_clip) {
			op_value = upper_clip;
			VL53LB_HAP_LOGD("Clipping to upper bound\n");
		}
	}

	return op_value;
}

int32_t vl53lb_xc1_maths_linear_interp(
	int32_t   x,
	int32_t   x0,
	int32_t   x1,
	int32_t   y0,
	int32_t   y1)
{

	int32_t  xd        = x - x0;
	int32_t  interp_x  = x1 - x0;
	int32_t  interp_y  = y1 - y0;
	int64_t  interp_mult  = 0;
	int64_t  interp_div   = 0;
	int64_t  interp_value = 0;

	if (interp_x != 0) {
		interp_mult = VL53LB_MULS_32X32_64(xd, interp_y);

		if (interp_mult < 0) {
			interp_mult -= VL53LB_DIV_64D64_64(interp_x, 2);
			VL53LB_HAP_LOGD("Rounding down negative\n");
		} else {
			interp_mult += VL53LB_DIV_64D64_64(interp_x, 2);
			VL53LB_HAP_LOGD("Rounding up positive\n");
		}

		interp_div = VL53LB_DIV_64D64_64(interp_mult, interp_x);
		interp_value = y0 + interp_div;
	}

	return (int32_t)interp_value;
}

int32_t vl53lb_xc1_maths_ln(
	int32_t  ip_value)
{

	uint32_t idx      = 0U;
	int32_t  op_value = 0;

	if (ip_value <= lut_lin_data[0]) {

		op_value = lut_log_data[0];
		VL53LB_HAP_LOGD("Using min LUT value\n");

	} else if (ip_value >=
			lut_lin_data[VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE - 1]) {

		op_value = lut_log_data[VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE - 1];
		VL53LB_HAP_LOGD("Using max LUT value\n");

	} else {

		while ((lut_lin_data[idx + 1] <= ip_value) &&
			(idx < (VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE - 2))) {
			idx++;
			VL53LB_HAP_LOGD("Finding LUT index\n");
		}

		op_value =
			vl53lb_xc1_maths_linear_interp(
				ip_value,
				lut_lin_data[idx],
				lut_lin_data[idx + 1],
				lut_log_data[idx],
				lut_log_data[idx + 1]);
	}

	return op_value;
}

int32_t vl53lb_xc1_maths_exp(
	int32_t  ip_value)
{

	uint32_t idx      = 0U;
	int32_t  op_value = 0;

	if (ip_value <= lut_log_data[0]) {

		op_value = lut_lin_data[0];
		VL53LB_HAP_LOGD("Using min LUT value\n");

	} else if (ip_value >=
			lut_log_data[VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE - 1]) {

		op_value = lut_lin_data[VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE - 1];
		VL53LB_HAP_LOGD("Using max LUT value\n");

	} else {

		while ((lut_log_data[idx + 1] <= ip_value) &&
			(idx < (VL53LB_DEF__XC1_MATHS_LN_LUT_SIZE - 2))) {
			idx++;
			VL53LB_HAP_LOGD("Finding LUT index\n");
		}

		op_value =
			vl53lb_xc1_maths_linear_interp(
				ip_value,
				lut_log_data[idx],
				lut_log_data[idx + 1],
				lut_lin_data[idx],
				lut_lin_data[idx + 1]);
	}

	return op_value;
}
