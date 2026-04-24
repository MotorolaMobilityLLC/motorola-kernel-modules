/*******************************************************************************
* @file    vl53lb_hap_common_init.h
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

#ifndef __VL53LB_HAP_COMMON_INIT_H__
#define __VL53LB_HAP_COMMON_INIT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"

int32_t vl53lb_hap_common_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hap_cal_dss_update(
	struct  vl53lb_hap_calibration_defect_map  *pdefect_map,
	struct  vl53lb_hap_calibration_dss         *pdss);

int32_t vl53lb_device_cfg_set_distance_mode(
	uint32_t                       distance_mode,
	struct vl53lb_hap_device_cfg  *pcfg);

uint32_t vl53lb_device_cfg_get_distance_mode(
	struct vl53lb_hap_device_cfg  *pcfg);

int32_t vl53lb_device_cfg_init(
	uint32_t                        distance_mode,
	struct vl53lb_hap_device_cfg   *pcfg);

int32_t vl53lb_hap_cfg_meta_init(
	struct vl53lb_hap_algo_input   *pdevice);

#ifdef __cplusplus
}
#endif

#endif
