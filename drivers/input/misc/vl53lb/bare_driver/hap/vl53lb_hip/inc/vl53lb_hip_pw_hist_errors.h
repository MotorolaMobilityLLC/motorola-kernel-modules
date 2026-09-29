/*******************************************************************************
* @file    vl53lb_hip_pw_hist_errors.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_HIP_PW_HIST_ERRORS_H_
#define VL53LB_HIP_PW_HIST_ERRORS_H_

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP_PW_HIST_NO_ERROR \
	((uint32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HIP_PW_HIST_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_HIP_PW_HIST_FUNC_ID__GET_VERSION \
	((uint8_t) 1U)
#define VL53LB_HIP_PW_HIST_FUNC_ID__INIT \
	((uint8_t) 2U)
#define VL53LB_HIP_PW_HIST_FUNC_ID__MAIN \
	((uint8_t) 3U)
#define VL53LB_HIP_PW_HIST_FUNC_ID__FINI \
	((uint8_t) 4U)

#define VL53LB_HIP_PW_HIST_ERROR_HIST_NO_OF_BINS_INVALID \
	((uint8_t) 128U)

#define VL53LB_HIP_PW_HIST_ERROR_XTALK_NO_OF_BINS_INVALID \
	((uint8_t) 129U)

#define VL53LB_HIP_PW_HIST_ERROR_START_WINDOW_NOT_LT_SEARCH \
	((uint8_t) 130U)

#define VL53LB_HIP_PW_HIST_ERROR_END_WINDOW_NOT_GT_SEARCH \
	((uint8_t) 131U)

#define VL53LB_HIP_PW_HIST_ERROR_FILTER_HALF_WIDTH_INVALID \
	((uint8_t) 132U)

#ifdef __cplusplus
}
#endif

#endif
