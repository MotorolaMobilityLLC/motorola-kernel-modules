/*******************************************************************************
* @file    vl53lb_hip_refl_est_errors.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_REFL_EST_ERRORS_H__
#define __VL53LB_HIP_REFL_EST_ERRORS_H__

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP_REFL_EST_NO_ERROR \
	((int32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HIP_REFL_EST_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_HIP_REFL_EST_FUNC_ID__GET_VERSION \
	((uint8_t) 1U)
#define VL53LB_HIP_REFL_EST_FUNC_ID__SET_CONFIG \
	((uint8_t) 2U)
#define VL53LB_HIP_REFL_EST_FUNC_ID__SET_INPUT \
	((uint8_t) 3U)
#define VL53LB_HIP_REFL_EST_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 4U)
#define VL53LB_HIP_REFL_EST_FUNC_ID__START_RNG_INIT \
	((uint8_t) 5U)
#define VL53LB_HIP_REFL_EST_FUNC_ID__MAIN \
	((uint8_t) 6U)

#ifdef __cplusplus
}
#endif

#endif
