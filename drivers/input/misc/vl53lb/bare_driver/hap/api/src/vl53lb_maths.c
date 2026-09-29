/*******************************************************************************
* @file    vl53lb_maths.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_maths.h"
#include "vl53lb_maths_luts.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_maths_limits.h"
#include "vl53lb_maths_version.h"
#include "vl53lb_hap_platform_log.h"

#define  VL53LB_MATHS_ABS_INT32_MIN  0x80000000U

int32_t vl53lb_maths_get_version(
		struct vl53lb_version *pversion)
{
	int32_t status = VL53LB_MATHS_ERROR__OK;

	if (pversion == NULL) {
		status = VL53LB_MATHS_ERROR__NULL_PTR;
		return status;
	}

	pversion->major = VL53LB_MATHS_LAYER_MAJOR;
	pversion->minor = VL53LB_MATHS_LAYER_MINOR;
	pversion->build = VL53LB_MATHS_LAYER_BUILD;
	pversion->revision = VL53LB_MATHS_LAYER_REVISION;

	return status;
}

uint32_t vl53lb_maths_leading_zero_count(uint32_t u32_value)
{

	uint32_t lzc = 32U;

	if (u32_value == 0U) {
		VL53LB_HAP_LOGD("u32_value is zero, returning 32\n");
		return lzc;
	}

	lzc = (uint32_t)VL53LB_LEADING_ZERO_COUNT(u32_value);

	return lzc;
}

uint32_t vl53lb_maths_abs_value(int32_t s32_value)
{

	if (s32_value == VL53LB_INT32_MIN) {
		VL53LB_HAP_LOGD(
			"s32_value is VL53LB_INT32_MIN, returning 0x%08x\n",
			VL53LB_MATHS_ABS_INT32_MIN);
		return VL53LB_MATHS_ABS_INT32_MIN;
	}

	return (uint32_t)VL53LB_ABS_VALUE(s32_value);
}

uint32_t vl53lb_maths_mult_32x32_32(
	uint32_t   a0,
	uint32_t   a1,
	uint32_t   ds)
{

	uint64_t tmp64u0 = 0U;

	tmp64u0 = VL53LB_MUL_32X32_64(a0, a1);
	if (ds > 0U) {
		VL53LB_HAP_LOGD("Down shifting by %u bits\n", ds);
		tmp64u0 >>= ds;
	}

	if (tmp64u0 > (uint64_t)VL53LB_UINT32_MAX) {
		VL53LB_HAP_LOGD(
			"Overflow detected, clipping to max uint32_t\n");
		tmp64u0 = (uint64_t)VL53LB_UINT32_MAX;
	}

	return (uint32_t)tmp64u0;
}

uint32_t vl53lb_maths_div_32x32_32(
	uint32_t   dividend,
	uint32_t   divisor,
	uint32_t   up_shift)
{

	uint64_t tmp64u0 = 0U;
	uint64_t tmp64u1 = 0U;

	tmp64u0 = (uint64_t)dividend;
	if (up_shift > 0U) {
		VL53LB_HAP_LOGD("Up shifting by %u bits\n", up_shift);
		tmp64u0 <<= up_shift;
	}

	if (divisor > 0U) {
		VL53LB_HAP_LOGD("Dividing by %u\n", divisor);
		tmp64u1 = VL53LB_DIV_64D64_64(tmp64u0, (uint64_t)divisor);
	}

	if (tmp64u1 > (uint64_t)VL53LB_UINT32_MAX) {
		VL53LB_HAP_LOGD(
			"Overflow detected, clipping to max uint32_t\n");
		tmp64u1 = (uint64_t)VL53LB_UINT32_MAX;
	}

	return (uint32_t)tmp64u1;
}

void vl53lb_maths_ffp_set_u32(
	uint32_t                    u32_value,
	uint32_t                    frac_bits,
	struct  vl53lb_maths_ffp_u32_t   *pop)
{

	pop->u32_value = u32_value;
	pop->frac_bits = frac_bits;
}

uint32_t vl53lb_maths_ffp_get_u32(
	const struct  vl53lb_maths_ffp_u32_t   *pip,
	uint32_t                          op_frac_bits)
{

	uint64_t tmp64u = (uint64_t)pip->u32_value;
	uint32_t down_shift = 0U;

	if (pip->frac_bits > op_frac_bits) {
		down_shift = pip->frac_bits - op_frac_bits;

		if (down_shift > 0U) {
			VL53LB_HAP_LOGD(
				"Down shifting by %u bits\n", down_shift);
			tmp64u += ((uint64_t)1U << (down_shift - 1U));
		}
		tmp64u >>= down_shift;
	} else {
		VL53LB_HAP_LOGD(
			"No down shift required, frac_bits %u <= %u\n",
			pip->frac_bits, op_frac_bits);
		tmp64u <<= (uint64_t)(op_frac_bits - pip->frac_bits);
	}

	if (tmp64u > VL53LB_UINT32_MAX) {
		tmp64u = VL53LB_UINT32_MAX;
		VL53LB_HAP_LOGD(
			"Overflow detected, clipping to max uint32_t\n");
	}

	return (uint32_t)tmp64u;
}

void vl53lb_maths_ffp_opt_u32(
	const struct  vl53lb_maths_ffp_u32_t   *pip,
	struct  vl53lb_maths_ffp_u32_t   *pop)
{

	uint32_t lzc = vl53lb_maths_leading_zero_count(pip->u32_value);

	if (lzc > (31U - pip->frac_bits)) {
		VL53LB_HAP_LOGD(
			"lzc %u is greater than 31 - frac_bits %u\n",
			lzc, pip->frac_bits);
		lzc = 31U - pip->frac_bits;
	}

	pop->u32_value = pip->u32_value << lzc;
	pop->frac_bits = pip->frac_bits + lzc;
}

int32_t vl53lb_maths_ffp_add_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip0,
	const struct  vl53lb_maths_ffp_u32_t  *pip1,
	struct  vl53lb_maths_ffp_u32_t  *pop)
{

	int32_t  status = VL53LB_MATHS_ERROR__OK;
	uint32_t x0, f0, x1, f1, f = 0U;

	struct vl53lb_maths_ffp_u32_t  tmp0 = {0};
	struct vl53lb_maths_ffp_u32_t  tmp1 = {0};

	struct vl53lb_maths_ffp_u32_t  *ptmp0 = &tmp0;
	struct vl53lb_maths_ffp_u32_t  *ptmp1 = &tmp1;

	vl53lb_maths_ffp_opt_u32(pip0, ptmp0);
	vl53lb_maths_ffp_opt_u32(pip1, ptmp1);

	x0 = ptmp0->u32_value;
	f0 = ptmp0->frac_bits;

	x1 = ptmp1->u32_value;
	f1 = ptmp1->frac_bits;

	if (f0 > f1) {
		x0 = (x0 >> (f0 - f1));
		f = f1;
	} else {
		x1 = (x1 >> (f1 - f0));
		f = f0;
	}

	if (x1 > (0xFFFFFFFFU - x0)) {
		if (f != 0U) {
			f -= 1U;
			x0 = (x0 >> 1U);
			x1 = (x1 >> 1U);
			pop->u32_value = x0 + x1;
			pop->frac_bits = f;
		} else {
			pop->u32_value = 0xFFFFFFFFU;
			pop->frac_bits = 0U;
			status = VL53LB_MATHS_ERROR__OVERFLOW;
		}
	} else {
		pop->u32_value = x0 + x1;
		pop->frac_bits = f;
	}

	return status;
}

int32_t vl53lb_maths_ffp_div_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip0,
	const struct  vl53lb_maths_ffp_u32_t  *pip1,
	struct  vl53lb_maths_ffp_u32_t  *pop)
{

	int32_t  status = VL53LB_MATHS_ERROR__DIVIDE_BY_ZERO;
	uint32_t ip0_lzc = vl53lb_maths_leading_zero_count(pip0->u32_value);
	uint32_t ip0_ups = ip0_lzc + 31U;
	uint64_t tmp64u  = 0U;
	uint32_t ms_word = 0U;
	uint32_t div_lzc = 0U;
	uint32_t div_dns = 0U;

	uint32_t frac_bits = 0U;
	uint32_t frac_dns  = 0U;

	if (pip1->u32_value > 0U) {

		tmp64u = (uint64_t)pip0->u32_value << ip0_ups;
		tmp64u = VL53LB_DIV_64D64_64(tmp64u, (uint64_t)pip1->u32_value);

		ms_word = (uint32_t)(tmp64u >> 32U);
		div_lzc = vl53lb_maths_leading_zero_count(ms_word);
		div_dns = 32U - div_lzc;

		if (div_dns > 0U) {
			tmp64u >>= div_dns;
			VL53LB_HAP_LOGD(
				"Down shifting by %u bits to fit in 32-bits\n",
				div_dns);
		}

		if ((pip0->frac_bits + ip0_ups) >=
				(pip1->frac_bits + div_dns)) {

			frac_bits = (pip0->frac_bits + ip0_ups);
			frac_bits -= (pip1->frac_bits + div_dns);

			if (frac_bits > 31U) {
				frac_dns = frac_bits - 31U;
				tmp64u >>= frac_dns;
				frac_bits = 31U;
			}

			pop->u32_value = (uint32_t)(tmp64u & VL53LB_UINT32_MAX);
			pop->frac_bits = frac_bits;
			status = VL53LB_MATHS_ERROR__OK;

		} else {
			pop->u32_value = VL53LB_UINT32_MAX;
			pop->frac_bits = 0U;
			status = VL53LB_MATHS_ERROR__OVERFLOW;
		}

	} else {
		pop->u32_value = 0U;
		pop->frac_bits = 0U;
		status = VL53LB_MATHS_ERROR__DIVIDE_BY_ZERO;
	}

	return status;
}

int32_t vl53lb_maths_ffp_mult_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip0,
	const struct  vl53lb_maths_ffp_u32_t  *pip1,
	struct  vl53lb_maths_ffp_u32_t  *pop)
{

	int32_t status = 0;

	uint64_t tmp64u = VL53LB_MUL_32X32_64(pip0->u32_value, pip1->u32_value);
	uint32_t ms_word = (uint32_t)(tmp64u >> 32U);

	uint32_t lzc = vl53lb_maths_leading_zero_count(ms_word);
	uint32_t down_shift = 32U - lzc;
	uint32_t value_bits64 = 32U + down_shift;
	uint32_t frac_bits64 = pip0->frac_bits + pip1->frac_bits;

	if ((frac_bits64 + 1U) >= value_bits64) {
		VL53LB_HAP_LOGD(
			"frac_bits64 %u + 1 >= %u, adjusting down_shift\n",
			frac_bits64, value_bits64);
		down_shift = frac_bits64 - 31U;
	}

	if (frac_bits64 < down_shift) {

		pop->u32_value = VL53LB_UINT32_MAX;
		pop->frac_bits = 0U;
		status = VL53LB_MATHS_ERROR__OVERFLOW;

	} else {

		pop->u32_value =
			(uint32_t)((tmp64u >> down_shift) & VL53LB_UINT32_MAX);
		pop->frac_bits = frac_bits64 - down_shift;
		status = VL53LB_MATHS_ERROR__OK;
	}

	return status;
}

void vl53lb_maths_ffp_sqrt_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip,
	struct  vl53lb_maths_ffp_u32_t  *pop)
{

	uint32_t x = pip->u32_value;
	uint32_t f = pip->frac_bits;
	uint32_t odd_frac_bits = f & 0x0001U;

	if ((odd_frac_bits > 0U) && (f > 0U)) {
		x >>= 1U;
		f -= 1U;
	}

	pop->u32_value = VL53LB_INTEGER_SQRT(x);
	pop->frac_bits = f >> 1U;
}
