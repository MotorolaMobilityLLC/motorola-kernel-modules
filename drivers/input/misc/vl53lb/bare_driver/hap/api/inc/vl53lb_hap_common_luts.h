/*******************************************************************************
* @file    vl53lb_hap_common_luts.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_HAP_COMMON_LUTS_H_
#define VL53LB_HAP_COMMON_LUTS_H_

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DISTANCE_MODE__SHORT \
	((uint32_t) 0U)

#define VL53LB_DISTANCE_MODE__MEDIUM \
	((uint32_t) 1U)

#define VL53LB_DISTANCE_MODE__LONG \
	((uint32_t) 2U)

#define VL53LB_DISTANCE_MODE__EXTENDED \
	((uint32_t) 3U)

#define VL53LB_DISTANCE_MODE__SPARE \
	((uint32_t) 4U)

#define VL53LB_DISTANCE_MODE__INVALID \
	((uint32_t) 5U)

#define VL53LB_PULSE_SHAPE_SELECT__SHORT \
	((uint32_t) 0U)

#define VL53LB_PULSE_SHAPE_SELECT__MEDIUM \
	((uint32_t) 1U)

#define VL53LB_PULSE_SHAPE_SELECT__LONG \
	((uint32_t) 2U)

#define VL53LB_PULSE_SHAPE_SELECT__EXTENDED \
	((uint32_t) 3U)

#define VL53LB_PULSE_SHAPE_SELECT__SPARE \
	((uint32_t) 4U)

#define VL53LB_PULSE_SHAPE_SELECT__INVALID \
	((uint32_t) 5U)

#define VL53LB_TIMING___CAL_SELECT__SHORT \
	((uint32_t) 0U)

#define VL53LB_TIMING___CAL_SELECT__MEDIUM \
	((uint32_t) 1U)

#define VL53LB_TIMING___CAL_SELECT__LONG \
	((uint32_t) 2U)

#define VL53LB_TIMING___CAL_SELECT__EXTENDED \
	((uint32_t) 2U)

#define VL53LB_TIMING___CAL_SELECT__SPARE \
	((uint32_t) 2U)

#define VL53LB_TIMING___CAL_SELECT__INVALID \
	((uint32_t) 3U)

#define VL53LB_HIST_TYPE__INVALID \
	((uint8_t) 0U)

#define VL53LB_HIST_TYPE__RTN_ARRAY \
	((uint8_t) 1U)

#define VL53LB_HIST_TYPE__REF_ARRAY \
	((uint8_t) 2U)

#define VL53LB_HIST_TYPE__PHASE_CAL \
	((uint8_t) 3U)

#define VL53LB_HIST_TYPE__XTALK \
	((uint8_t) 4U)

#define VL53LB_TARGET_STATUS__INVALID_NO_TARGET_ABOVE_SNR_THRESHOLD \
	((uint32_t) 0U)

#define VL53LB_TARGET_STATUS__INVALID_PW_HIST_FAIL \
	((uint32_t) 1U)

#define VL53LB_TARGET_STATUS__INVALID_SNR_FAIL \
	((uint32_t) 2U)

#define VL53LB_TARGET_STATUS__INVALID_SNR_FAIL_GROUND_BOUNCE \
	((uint32_t) 3U)

#define VL53LB_TARGET_STATUS__INVALID_DBL_REFLECTION_FAIL \
	((uint32_t) 4U)

#define VL53LB_TARGET_STATUS__VALID \
	((uint32_t) 5U)

#define VL53LB_TARGET_STATUS__VALID_1ST_RNG \
	((uint32_t) 6U)

#define VL53LB_TARGET_STATUS__VALID_MERGED_PULSE \
	((uint32_t) 9U)

#define VL53LB_TARGET_STATUS__VALID_PILE_UP \
	((uint32_t) 17U)

#define VL53LB_TARGET_STATUS__VALID_CLIPPED \
	((uint32_t) 19U)

#define VL53LB_TARGET_STATUS__VALID_XTALK \
	((uint32_t) 20U)

#define VL53LB_TARGET_STATUS__VALID_HIGH_REFLECTANCE \
	((uint32_t) 21U)

#define VL53LB_TARGET_NB_STATUS \
	((uint32_t) 12U)
#define VL53LB_HIP_CFG_MODE__DISABLED \
	((uint8_t) 0U)
#define VL53LB_HIP_CFG_MODE__ENABLED \
	((uint8_t) 1U)
#define VL53LB_HIP_CFG_TARGET_SEL__CLOSEST \
	((uint8_t) 0U)
#define VL53LB_HIP_CFG_TARGET_SEL__STRONGEST \
	((uint8_t) 1U)
#define VL53LB_HIP_CFG_AMBIENT_SEL__CORR_INIT \
	((uint8_t) 0U)
#define VL53LB_HIP_CFG_AMBIENT_SEL__CORR_MIN \
	((uint8_t) 1U)
#define VL53LB_HIP_XTALK_CORR_MODE__DISABLED \
	((uint8_t) 0U)
#define VL53LB_HIP_XTALK_CORR_MODE__ENABLED \
	((uint8_t) 1U)
#define VL53LB_HIP_XTALK_CORR_SRC_SEL__DEFAULT \
	((uint8_t) 0U)
#define VL53LB_HIP_XTALK_CORR_SRC_SEL__ADAPTIVE \
	((uint8_t) 1U)

#ifdef __cplusplus
}
#endif

#endif
