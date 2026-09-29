/*******************************************************************************
* @file    vl53lb_hip_corr1_defs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_HIP_CORR1_DEFS_H_
#define VL53LB_HIP_CORR1_DEFS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__HIP_CORR1_MAX_BINS \
	((uint32_t) VL53LB_DEF__HIP_HIST_MAX_BINS + VL53LB_DEF__CORR_FILTER_COEFFS_SIZE)
#define VL53LB_DEF__HIP_CORR1_CLOSEST_MAX_BINS \
	((uint32_t) 20U)
#define VL53LB_DEF__HIP_CORR1_FILTER_COEFF_INTEGER_BITS \
	((uint32_t) 1U)
#define VL53LB_DEF__HIP_CORR1_FILTER_COEFF_FRAC_BITS \
	((uint32_t) 4U)
#define VL53LB_DEF__HIP_CORR1_FILTER_COEFF_SZ_BITS \
	((uint32_t) 5U)
#define VL53LB_DEF__HIP_CORR1_FILTER_COEFF_MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__HIP_CORR1_FILTER_COEFF_MAX \
	((uint32_t) 31U)

#ifdef __cplusplus
}
#endif

#endif
