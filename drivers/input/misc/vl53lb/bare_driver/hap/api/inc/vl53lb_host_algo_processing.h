/*******************************************************************************
* @file    vl53lb_host_algo_processing.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HOST_ALGO_PROCESSING_H__
#define __VL53LB_HOST_ALGO_PROCESSING_H__

#include "vl53lb_host_algo_processing_structs.h"
#include "vl53lb_results_data.h"
#include "vl53lb_populate_results_defs.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define VL53LB_HOST_ALGO_PROCESSING_CONFIG_BUFFER_SIZE ((uint32_t) 193U)

#define VL53LB_HOST_ALGO_PROCESSING_XTALK_BUFFER_SIZE ((uint32_t) 30U)

#define VL53LB_HOST_ALGO_PROCESSING_RANGE_SIZE ((int32_t) 585)

#define VL53LB_HOST_ALGO_PROCESSING_RESULTS_FILTER_0 \
		VL53LB_POPULATE_RESULTS_PRESET_ID_0

#define VL53LB_HOST_ALGO_PROCESSING_RESULTS_FILTER_1 \
		VL53LB_POPULATE_RESULTS_PRESET_ID_1

#define VL53LB_HOST_ALGO_PROCESSING_RESULTS_FILTER_2 \
		VL53LB_POPULATE_RESULTS_PRESET_ID_2

#define VL53LB_HOST_ALGO_PROCESSING_RESULTS_FILTER_3 \
		VL53LB_POPULATE_RESULTS_PRESET_ID_3

#define VL53LB_HOST_ALGO_PROCESSING_COVERGLASS_PRESET \
		((uint32_t) 0x1000U)

int32_t vl53lb_host_algo_processing_version(
		struct vl53lb_host_algo_processing_versions *pversion);

int32_t vl53lb_host_algo_processing_init(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_results_data *presults);

int32_t vl53lb_host_algo_processing(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_results_data *presults,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_config_mapper(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_config_xtalk(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_config_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

#define VL53LB_HOST_ALGO_PROCESSING_NVM_BUFFER_SIZE ((uint32_t) 61U)

int32_t vl53lb_host_algo_processing_nvm_calibration_mapper(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED

int32_t vl53lb_host_algo_processing_timing(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_timing_dev *palgo);

#endif

int32_t vl53lb_host_algo_processing_adaptive_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_adaptive_decode(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_calibration_adaptive(
		struct vl53lb_host_algo_processing_dev *pdev,
		uint8_t *pbuff, uint32_t buff_size);

#ifdef __cplusplus
}
#endif

#endif
