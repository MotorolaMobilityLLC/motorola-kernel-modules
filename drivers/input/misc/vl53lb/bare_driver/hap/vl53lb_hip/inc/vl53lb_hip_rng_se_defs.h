/*******************************************************************************
* @file    vl53lb_hip_rng_se_defs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_HIP_RNG_SE_DEFS_H_
#define VL53LB_HIP_RNG_SE_DEFS_H_

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__RNG_SIGMA_COEFF__INTEGER_BITS \
	((uint32_t) 4U)
#define VL53LB_DEF__RNG_SIGMA_COEFF__FRAC_BITS \
	((uint32_t) 12U)
#define VL53LB_DEF__RNG_SIGMA_COEFF__SZ_BITS \
	((uint32_t) 16U)
#define VL53LB_DEF__RNG_SIGMA_COEFF__UNITY \
	((uint32_t) 4096U)
#define VL53LB_DEF__RNG_SIGMA_COEFF__ROUND \
	((uint32_t) 2048U)
#define VL53LB_DEF__RNG_SIGMA_COEFF__MIN \
	((uint32_t) 1U)
#define VL53LB_DEF__RNG_SIGMA_COEFF__MAX \
	((uint32_t) 65535U)
#define VL53LB_DEF__RNG_SE_INPUT_EVENTS__INTEGER_BITS \
	((uint32_t) 28U)
#define VL53LB_DEF__RNG_SE_INPUT_EVENTS__FRAC_BITS \
	((uint32_t) 0U)
#define VL53LB_DEF__RNG_SE_INPUT_EVENTS__SZ_BITS \
	((uint32_t) 28U)
#define VL53LB_DEF__RNG_SE_INPUT_EVENTS__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__RNG_SE_INPUT_EVENTS__MAX \
	((uint32_t) 268435455U)
#define VL53LB_DEF__RNG_SE_INTERNAL_EVENTS__INTEGER_BITS \
	((uint32_t) 27U)
#define VL53LB_DEF__RNG_SE_INTERNAL_EVENTS__FRAC_BITS \
	((uint32_t) 0U)
#define VL53LB_DEF__RNG_SE_INTERNAL_EVENTS__SZ_BITS \
	((uint32_t) 27U)
#define VL53LB_DEF__RNG_SE_INTERNAL_EVENTS__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__RNG_SE_INTERNAL_EVENTS__MAX \
	((uint32_t) 134217727U)
#define VL53LB_DEF__RNG_SIGMA_MM__INTEGER_BITS \
	((uint32_t) 10U)
#define VL53LB_DEF__RNG_SIGMA_MM__FRAC_BITS \
	((uint32_t) 6U)
#define VL53LB_DEF__RNG_SIGMA_MM__SZ_BITS \
	((uint32_t) 16U)
#define VL53LB_DEF__RNG_SIGMA_MM__UNITY \
	((uint32_t) 64U)
#define VL53LB_DEF__RNG_SIGMA_MM__ROUND \
	((uint32_t) 32U)
#define VL53LB_DEF__RNG_SIGMA_MM__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__RNG_SIGMA_MM__MAX \
	((uint32_t) 65535U)

#ifdef __cplusplus
}
#endif

#endif
