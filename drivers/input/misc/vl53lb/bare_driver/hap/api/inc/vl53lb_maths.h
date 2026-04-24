/*******************************************************************************
* @file    vl53lb_maths.h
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

#ifndef __VL53LB_MATHS_FUNCS_H__
#define __VL53LB_MATHS_FUNCS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_maths_structs.h"

int32_t vl53lb_maths_get_version(struct vl53lb_version *pversion);

uint32_t vl53lb_maths_leading_zero_count(uint32_t u32_value);

uint32_t vl53lb_maths_mult_32x32_32(
	uint32_t   a0,
	uint32_t   a1,
	uint32_t   ds);

uint32_t vl53lb_maths_div_32x32_32(
	uint32_t   dividend,
	uint32_t   divisor,
	uint32_t   up_shift);

void vl53lb_maths_ffp_set_u32(uint32_t u32_value,
				 uint32_t frac_bits,
				 struct vl53lb_maths_ffp_u32_t  *pop);

uint32_t vl53lb_maths_ffp_get_u32(const struct  vl53lb_maths_ffp_u32_t   *pip,
				  uint32_t op_frac_bits);

void vl53lb_maths_ffp_opt_u32(const struct  vl53lb_maths_ffp_u32_t *pip,
			      struct vl53lb_maths_ffp_u32_t   *pop);

int32_t vl53lb_maths_ffp_add_u32(const struct vl53lb_maths_ffp_u32_t  *pip0,
			 const struct vl53lb_maths_ffp_u32_t *pip1,
			 struct vl53lb_maths_ffp_u32_t *pop);

int32_t vl53lb_maths_ffp_div_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip0,
	const struct  vl53lb_maths_ffp_u32_t  *pip1,
	struct  vl53lb_maths_ffp_u32_t  *pop);

int32_t vl53lb_maths_ffp_mult_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip0,
	const struct  vl53lb_maths_ffp_u32_t  *pip1,
	struct  vl53lb_maths_ffp_u32_t  *pop);

void vl53lb_maths_ffp_sqrt_u32(
	const struct  vl53lb_maths_ffp_u32_t  *pip,
	struct  vl53lb_maths_ffp_u32_t  *pop);

#ifdef __cplusplus
}
#endif

#endif
