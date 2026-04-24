/*******************************************************************************
* @file    vl53lb_hap_common_errors.h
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

#ifndef __VL53LB_HAP_COMMON_ERRORS_H__
#define __VL53LB_HAP_COMMON_ERRORS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"

#define VL53LB_HOST_ALGO_PROCESSING_ID				((uint8_t) 1U)

#define VL53LB_RANGE_PACKET_MAPPER_ID				((uint8_t) 11U)

#define VL53LB_MEDIAN_DMAX_ID					((uint8_t) 12U)

#define VL53LB_MEDIAN_SIGMA_ESTIMATOR_ID			((uint8_t) 13U)

#define VL53LB_MINIMUM_DMAX_ID					((uint8_t) 14U)

#define VL53LB_MINIMUM_SIGMA_ESTIMATOR_ID			((uint8_t) 15U)

#define VL53LB_REFLECTANCE_ESTIMATOR_ID				((uint8_t) 16U)

#define VL53LB_TIMING_DITHER_ID					((uint8_t) 17U)

#define VL53LB_DEPTH16_ID					((uint8_t) 18U)

#define VL53LB_XTALK_SHAPE_ID					((uint8_t) 19U)

#define VL53LB_CONFIG_MAPPER_ID					((uint8_t) 20U)

#define VL53LB_NVM_CALIBRATION_MAPPER_ID			((uint8_t) 21U)

#define VL53LB_TIMING_DITHER_LUT_ID				((uint8_t) 22U)

#define VL53LB_CFG_TOOL_ID					((uint8_t) 26U)

#define VL53LB_OFFSET_CAL_GEN1_ID				((uint8_t) 27U)

#define VL53LB_XTALK_CAL_GEN1_ID				((uint8_t) 28U)

#define VL53LB_XTALK_CAL_GEN2_ID				((uint8_t) 29U)

#define VL53LB_HAP_COMMON_DATATYPE_ID				((uint8_t) 30U)

#define VL53LB_HIST_PIPE_GEN1_ID				((uint8_t) 31U)

#define VL53LB_HIST_PIPE_GEN2_ID				((uint8_t) 32U)

#define VL53LB_ADAPTIVE_XTALK_ID				((uint8_t) 33U)

#define VL53LB_HIP_COMMON_DATATYPE_ID				((uint8_t) 63U)

#define VL53LB_HIP_MATHS_LAYER_ID				((uint8_t) 64U)

#define VL53LB_HIP_ALGO_AMB_EVENTS_PER_BIN_ID			((uint8_t) 65U)

#define VL53LB_HIP_ALGO_AMB_RATE_CALC_ID			((uint8_t) 66U)

#define VL53LB_HIP_ALGO_MIN_CORR_VALUE_ID			((uint8_t) 67U)

#define VL53LB_HIP_ALGO_XTALK_MONITOR_ID			((uint8_t) 68U)

#define VL53LB_HIP_ALGO_ADAPTIVE_XTALK_ID			((uint8_t) 69U)

#define VL53LB_HIP_ALGO_XTALK_SHAPE_ID				((uint8_t) 70U)

#define VL53LB_HIP_ALGO_XTALK_HISTOGRAM_ID			((uint8_t) 71U)

#define VL53LB_HIP_ALGO_XTALK_CORRECTION_ID			((uint8_t) 72U)

#define VL53LB_HIP_ALGO_CORRELATOR_ID				((uint8_t) 73U)

#define VL53LB_HIP_ALGO_CORR_GEN1_ID				((uint8_t) 74U)

#define VL53LB_HIP_ALGO_CORR_GEN2_ID				((uint8_t) 75U)

#define VL53LB_HIP_ALGO_MIN_RANGE_CALC_ID			((uint8_t) 76U)

#define VL53LB_HIP_ALGO_PW_HIST_ID				((uint8_t) 77U)

#define VL53LB_HIP_ALGO_RANGE_SIGMA_EST_ID			((uint8_t) 78U)

#define VL53LB_HIP_ALGO_PEAK_RATE_CALC_ID			((uint8_t) 79U)

#define VL53LB_HIP_ALGO_MEDIAN_RANGE_CALC_ID			((uint8_t) 80U)

#define VL53LB_HIP_ALGO_TEST_UTILS_ID				((uint8_t) 81U)

#define VL53LB_HIP_ALGO_HIST_MODEL_ID				((uint8_t) 82U)

#define VL53LB_TARGET_ALGO_PROCESSING_ID			((uint8_t) 34U)

#define VL53LB_POPULATE_RESULTS_ID				((uint8_t) 35U)

#define VL53LB_OUTPUT_TARGET_FILTER_ID				((uint8_t) 36U)

#define VL53LB_CONFIDENCE_TARGET_FILTER_ID			((uint8_t) 37U)

#define VL53LB_HAP_COMMON_FUNC_ID__INVALID			((uint8_t) 0U)

#define VL53LB_HAP_COMMON_FUNC_ID__SET_CFG			((uint8_t) 1U)

#define VL53LB_HAP_COMMON_FUNC_ID__SET_DEFAULTS			((uint8_t) 2U)

#define VL53LB_HAP_COMMON_FUNC_ID__SET_INPUT			((uint8_t) 3U)

#define VL53LB_HAP_COMMON_FUNC_ID__GET_VERSION			((uint8_t) 4U)

#define VL53LB_HAP_COMMON_FUNC_ID__INIT				((uint8_t) 5U)

#define VL53LB_HAP_COMMON_FUNC_ID__CAL_DSS_UPDATE		((uint8_t) 6U)

#define VL53LB_HAP_COMMON_FUNC_ID__SET_DISTANCE_MODE		((uint8_t) 7U)

#define VL53LB_HAP_COMMON_FUNC_ID__GET_DISTANCE_MODE		((uint8_t) 8U)

#define VL53LB_HAP_COMMON_FUNC_ID__CFG_META_INIT		((uint8_t) 9U)

#define VL53LB_HAP_NO_ERR					((int32_t) 0)

#define VL53LB_HAP_ALGO_NOT_CONFIGURED				((int32_t) 1)

#define VL53LB_HAP_BAD_ARG					((int32_t) 2)

#define VL53LB_HAP_NOT_INITIALISED				((int32_t) 3)

#define VL53LB_HAP_INVALID_TUNING				((int32_t) 4)

#define VL53LB_HAP_NULL_PTR					((int32_t) 5)

#define VL53LB_HAP_INVALID_BUFFER_SIZE				((int32_t) 6)

#define VL53LB_HAP_INVALID_HIST_TYPE				((int32_t) 7)

#define VL53LB_HAP_INVALID_DEVICE_CFG_PARM			((int32_t) 8)

#define VL53LB_HAP_INVALID_DEVICE_CAL_PARM			((int32_t) 9)

#define VL53LB_HAP_INVALID_DEVICE_RESULTS_PARM			((int32_t) 10)

#define VL53LB_HAP_INVALID_DISTANCE_MODE			((int32_t) 11)

#define VL53LB_HAP_INVALID_CAL_SELECT				((int32_t) 12)

#define VL53LB_HAP_INVALID_ALGO_CFG_PARM			((int32_t) 13)

#define VL53LB_HAP_INVALID_ALGO_CAL_PARM			((int32_t) 14)

#define VL53LB_HAP_INVALID_ALGO_INPUT_PARM			((int32_t) 15)

#define VL53LB_HAP_ERROR_NO_VALID_SAMPLES			((int32_t) 16)

#define VL53LB_HAP_ERROR_ONLY_ONE_VALID_SAMPLE			((int32_t) 17)

#define VL53LB_HAP_ERROR_INSUFFICIENT_VALID_SAMPLES		((int32_t) 18)

#define VL53LB_HAP_ERROR_BIN_WIDTH_MM_IS_ZERO 			((int32_t) 19)

#define VL53LB_HAP_ERROR_BIN_DURATION_US_IS_ZERO 		((int32_t) 20)

#define VL53LB_HAP_ERROR_AMB_DURATION_US_IS_ZERO 		((int32_t) 21)

#define VL53LB_HAP_ERROR_RNG_DURATION_US_IS_ZERO 		((int32_t) 22)

#define VL53LB_HAP_ERROR_PK_DURATION_US_IS_ZERO 		((int32_t) 23)

#define VL53LB_HAP_ERROR_AMB_EVENTS_PER_BIN_SCALER_IS_ZERO	((int32_t) 24)

#define VL53LB_HAP_ERROR_CORR_SNR_THRESH_IS_ZERO		((int32_t) 25)

#define VL53LB_HAP_ERROR_CORR_EDGE_THRESH_CONFIDENCE_IS_ZERO	((int32_t) 26)

#define VL53LB_HAP_ERROR_RTN_EFFECTIVE_SPADS_IS_ZERO		((int32_t) 27)

#define VL53LB_HAP_ERROR_REF_EFFECTIVE_SPADS_IS_ZERO		((int32_t) 28)

#define VL53LB_HAP_ERROR_HIST_NO_OF_BINS_IS_ZERO 		((int32_t) 29)

#define VL53LB_HAP_ERROR_SHAPE_NO_OF_BINS_IS_ZERO		((int32_t) 30)

#define VL53LB_HAP_ERROR_MEDIAN_PHASE_IS_ZERO 			((int32_t) 31)

int32_t vl53lb_hap_error_handler(uint8_t algo_id, uint8_t func_id,
				 uint8_t error_code, uint8_t value);

void vl53lb_hap_error_decode(int32_t error);

#ifdef __cplusplus
}
#endif

#endif
