/*******************************************************************************
* @file    vl53lb_host_algo_processing_calibration.h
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

#ifndef __VL53LB_HOST_ALGO_PROCESSING_CALIBRATION_H__
#define __VL53LB_HOST_ALGO_PROCESSING_CALIBRATION_H__

#include "vl53lb_host_algo_processing_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HOST_ALGO_PROCESSING_CHARACTERIZATION_DATA_BUFFER_SIZE \
	((uint32_t) 448U)

int32_t vl53lb_host_algo_processing_calibration_init(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal);

int32_t vl53lb_host_algo_processing_calibration_config(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal);

int32_t vl53lb_host_algo_processing_calibration(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_calibration_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal,
		uint8_t *pbuff, uint32_t buff_size);

int32_t vl53lb_host_algo_processing_characterization_encode(
		struct vl53lb_host_algo_processing_dev *pdev,
		struct vl53lb_host_algo_processing_calibration_data *pcal,
		uint8_t *pbuff, uint32_t buff_size);

#ifdef __cplusplus
}
#endif

#endif
