/*******************************************************************************
* @file    vl53lb_hap_common_defs.h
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

#ifndef __VL53LB_HAP_COMMON_DEFS_H__
#define __VL53LB_HAP_COMMON_DEFS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__DISTANCE_MODE__DATA_SETS \
	((uint32_t) 4U)

#define VL53LB_DEF__CAL_OFFSET__DATA_SETS \
	((uint32_t) 3U)

#define VL53LB_DEF__RTN_MPX_SIZE \
	((uint32_t) 9U)

#define VL53LB_DEF__REF_MPX_SIZE \
	((uint32_t) 2U)

#define VL53LB_DEF__RTN_HIST_MAX_BINS \
	((uint32_t) 128U)

#define VL53LB_DEF__REF_HIST_MAX_BINS \
	((uint32_t) 32U)

#define VL53LB_DEF__HIP_HIST_MAX_BINS \
	((uint32_t) 128U)

#define VL53LB_DEF__MAX_TARGETS_PER_ZONE \
	((uint32_t) 8U)

#define VL53LB_DEF__CORR_FILTER_COEFFS_SIZE \
	((uint32_t) 5U)

#define VL53LB_DEF__MAX_RNG_SIGMA_COEFFS \
	((uint32_t) 3U)

#define VL53LB_DEF__SHAPE_LUT_SIZE \
	((uint32_t) 8U)

#define VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE \
	((uint32_t) 2U)

#define VL53LB_DEF__SHAPE_LEAKY_COEFF_SIZE \
	((uint32_t) 2U)

#define VL53LB_DEF__SHAPE_MAX_BINS \
	((uint32_t) 72U)

#define VL53LB_DEF__PROG_LUT_NON_APERTURE_SIZE \
	((uint32_t) 12U)

#define VL53LB_DEF__PROG_LUT_APERTURE_SIZE \
	((uint32_t) 4U)

#define VL53LB_DEF__RTN_DEFECT_MPX_SIZE \
	((uint32_t) 9U)

#define VL53LB_DEF__MPX_DEFECT_ALL_GOOD \
	((uint32_t) 0x0000U)

#define VL53LB_DEF__MPX_DEFECT_ALL_BAD \
	((uint32_t) 0xFFFFU)

#define VL53LB_DEF__MPX_DEFECT_RTN_1X_MASK \
	((uint32_t) 0xF5F5U)

#define VL53LB_DEF__MPX_DEFECT_RTN_5X_MASK \
	((uint32_t) 0x0A0AU)

#define VL53LB_DEF__MPX_DEFECT_REF_1X_MASK \
	((uint32_t) 0x0909U)

#define VL53LB_DEF__MPX_DEFECT_REF_7X_MASK \
	((uint32_t) 0x5252U)

#define VL53LB_DEF__MPX_DEFECT_REF_49X_MASK \
	((uint32_t) 0xA4A4U)

#define VL53LB_DEF__RTN_1X_MAX_GOOD_SPADS \
	((uint32_t) 108U)

#define VL53LB_DEF__RTN_5X_MAX_GOOD_SPADS \
	((uint32_t) 36U)

#ifdef __cplusplus
}
#endif

#endif
