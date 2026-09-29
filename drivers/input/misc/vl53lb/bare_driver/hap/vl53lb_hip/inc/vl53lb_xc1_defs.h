/*******************************************************************************
* @file    vl53lb_xc1_defs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_XC1_DEFS_H_
#define VL53LB_XC1_DEFS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__XC1_DISTANCE_MODE_SIZE \
	((uint32_t) 5U)
#define VL53LB_DEF__XC1_CFG_RATE_FRAC_BITS__MIN \
	((uint32_t) 12U)
#define VL53LB_DEF__XC1_CFG_RATE_FRAC_BITS__MAX \
	((uint32_t) 20U)
#define VL53LB_DEF__XC1_CFG_RATE_SCALER__MIN \
	((uint32_t) 1U)
#define VL53LB_DEF__XC1_CFG_RATE_SCALER__MAX \
	((uint32_t) 8192U)
#define VL53LB_DEF__XC1_CFG_SHAPE_LUT_SIZE__MIN \
	((uint32_t) 1U)
#define VL53LB_DEF__XC1_CFG_SHAPE_LUT_SIZE__MAX \
	((uint32_t) VL53LB_DEF__SHAPE_LUT_SIZE)
#define VL53LB_DEF__XC1_CFG_SHAPE_MEDIAN_BIN__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_CFG_SHAPE_MEDIAN_BIN__MAX \
	((uint32_t) VL53LB_DEF__SHAPE_LUT_SIZE - 1U)
#define VL53LB_DEF__XC1_MAX_SAMPLES \
	((uint32_t) 128U)
#define VL53LB_DEF__XC1_MAX_SHAPE_MAX_BINS \
	((uint32_t) 96U)
#define VL53LB_DEF__XC1_SHAPE_WINDOWS_SIZE \
	((uint32_t) 2U)
#define VL53LB_DEF__XC1_PHASE__INTEGER_BITS \
	((uint32_t) 8U)
#define VL53LB_DEF__XC1_PHASE__FRAC_BITS \
	((uint32_t) 10U)
#define VL53LB_DEF__XC1_PHASE__SZ_BITS \
	((uint32_t) 18U)
#define VL53LB_DEF__XC1_PHASE__UNITY \
	((uint32_t) 1024U)
#define VL53LB_DEF__XC1_PHASE__ROUND \
	((uint32_t) 512U)
#define VL53LB_DEF__XC1_PHASE__INVALID \
	((uint32_t) 262143U)
#define VL53LB_DEF__XC1_PHASE__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_PHASE__MAX \
	((uint32_t) 262142U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__INTEGER_BITS \
	((uint32_t) 24U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__FRAC_BITS \
	((uint32_t) 4U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__SZ_BITS \
	((uint32_t) 28U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__UNITY \
	((uint32_t) 16U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__ROUND \
	((uint32_t) 8U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_HIST_BIN_EVENTS__MAX \
	((uint32_t) 268435455U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__INTEGER_BITS \
	((uint32_t) 23U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__FRAC_BITS \
	((uint32_t) 4U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__SZ_BITS \
	((uint32_t) 27U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__UNITY \
	((uint32_t) 16U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__ROUND \
	((uint32_t) 8U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__INVALID \
	((uint32_t) 134217727U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_AMB_EVENTS_PER_BIN__MAX \
	((uint32_t) 134217726U)
#define VL53LB_DEF__XC1_SHAPE_BIN__INTEGER_BITS \
	((uint32_t) 1U)
#define VL53LB_DEF__XC1_SHAPE_BIN__FRAC_BITS \
	((uint32_t) 24U)
#define VL53LB_DEF__XC1_SHAPE_BIN__SZ_BITS \
	((uint32_t) 25U)
#define VL53LB_DEF__XC1_SHAPE_BIN__UNITY \
	((uint32_t) 16777216U)
#define VL53LB_DEF__XC1_SHAPE_BIN__ROUND \
	((uint32_t) 8388608U)
#define VL53LB_DEF__XC1_SHAPE_BIN__INVALID \
	((uint32_t) 33554431U)
#define VL53LB_DEF__XC1_SHAPE_BIN__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_SHAPE_BIN__MAX \
	((uint32_t) 16777216U)
#define VL53LB_DEF__XC1_SHAPE_LOG__INTEGER_BITS \
	((uint32_t) 5U)
#define VL53LB_DEF__XC1_SHAPE_LOG__FRAC_BITS \
	((uint32_t) 12U)
#define VL53LB_DEF__XC1_SHAPE_LOG__SZ_BITS \
	((uint32_t) 17U)
#define VL53LB_DEF__XC1_SHAPE_LOG__UNITY \
	((int32_t) 4096)
#define VL53LB_DEF__XC1_SHAPE_LOG__ROUND \
	((int32_t) 2048)
#define VL53LB_DEF__XC1_SHAPE_LOG__INVALID \
	((int32_t) 65535)
#define VL53LB_DEF__XC1_SHAPE_LOG__MIN \
	((int32_t) -65536)
#define VL53LB_DEF__XC1_SHAPE_LOG__MAX \
	((int32_t) 65534)
#define VL53LB_DEF__XC1_SHAPE_LUT_DATA__MIN \
	((uint32_t) 1U)
#define VL53LB_DEF__XC1_SHAPE_LUT_DATA__MAX \
	((uint32_t) ((1U << 8U) - 1U))
#define VL53LB_DEF__XC1_SHAPE_LUT_DATA__UNITY \
	((uint32_t) (1U << 8U))
#define VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__MAX \
	((uint32_t) ((1U << 16U) - 1U))
#define VL53LB_DEF__XC1_SHAPE_LEAKY_INIT__UNITY \
	((uint32_t) (1U << 16U))
#define VL53LB_DEF__XC1_SHAPE_LEAKY_COEFF__MIN \
	((uint32_t) 0U)
#define VL53LB_DEF__XC1_SHAPE_LEAKY_COEFF__MAX \
	((uint32_t) ((1U << 8U) - 1U))
#define VL53LB_DEF__XC1_SHAPE_LEAKY_COEFF__UNITY \
	((uint32_t) (1U << 8U))

#define VL53LB_DEF__XC1_CHAR_DATA_RATE_BUF_SZ \
	((uint32_t) 24U)

#define VL53LB_DEF__XC1_CHAR_DATA_MONITOR_BUF_SZ \
	((uint32_t) 32U)

#define VL53LB_DEF__XC1_CHAR_DATA_SHAPE_BUF_SZ \
	((uint32_t) 396U)

#define VL53LB_DEF__XC1_CHAR_DATA_BUF_SZ \
	((uint32_t) 452U)

#define VL53LB_DEF__XC1_CHAR_DATA_RATE_SHAPE_BUF_SZ \
	((uint32_t) 420U)

#define VL53LB_DEF__XC1_CAL_DATA_RATE_BUF_SZ \
	((uint32_t) 14U)

#define VL53LB_DEF__XC1_CAL_DATA_SHAPE_BUF_SZ \
	((uint32_t) 16U)

#define VL53LB_DEF__XC1_CAL_DATA_BUF_SZ \
	((uint32_t) 30U)

#ifdef __cplusplus
}
#endif

#endif
