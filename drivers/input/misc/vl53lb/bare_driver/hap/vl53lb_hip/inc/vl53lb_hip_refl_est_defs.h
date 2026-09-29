/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_hip_refl_est_defs.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_HIP_REFL_EST_DEFS_H_
#define VL53LB_HIP_REFL_EST_DEFS_H_

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__INTEGER_BITS \
	((int32_t) 6)
#define VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__FRAC_BITS \
	((int32_t) 2)
#define VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__SZ_BITS \
	((int32_t) 8)
#define VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__MIN \
	((int32_t) 0)
#define VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__MAX \
	((int32_t) 255)
#define VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__INTEGER_BITS \
	((uint32_t) 4U)
#define VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__FRAC_BITS \
	((uint32_t) 2U)
#define VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__SZ_BITS \
	((uint32_t) 6U)
#define VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__REFL_EST_CAL_REFLECTANCE_PC__MAX \
	((uint32_t) 63U)
#define VL53LB_DEF__REFL_EST_CAL_RATE_INTEGER_BITS \
	((uint32_t) 5U)
#define VL53LB_DEF__REFL_EST_CAL_RATE_FRAC_BITS \
	((uint32_t) 12U)
#define VL53LB_DEF__REFL_EST_CAL_RATE_SZ_BITS \
	((uint32_t) 17U)
#define VL53LB_DEF__REFL_EST_CAL_RATE_MCPS_PER_SPAD__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__REFL_EST_CAL_RATE_MCPS_PER_SPAD__MAX \
	((uint32_t) 131071U)
#define VL53LB_DEF__REFL_EST_SCALE_FACTOR__MIN \
	((int32_t) 0)
#define VL53LB_DEF__REFL_EST_SCALE_FACTOR__MAX \
	((int32_t) 32767)
#define VL53LB_DEF__TARGET_REFLECTANCE_PC__INTEGER_BITS \
	((uint32_t) 10U)
#define VL53LB_DEF__TARGET_REFLECTANCE_PC__FRAC_BITS \
	((uint32_t) 2U)
#define VL53LB_DEF__TARGET_REFLECTANCE_PC__SZ_BITS \
	((uint32_t) 12U)
#define VL53LB_DEF__TARGET_REFLECTANCE_PC__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__TARGET_REFLECTANCE_PC__MAX \
	((uint32_t) 4095U)

#ifdef __cplusplus
}
#endif

#endif
