/*******************************************************************************
* @file    vl53lb_hip_reflectance_estimator.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_REFLECTANCE_ESTIMATOR_H__
#define __VL53LB_HIP_REFLECTANCE_ESTIMATOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_refl_est_maps.h"

int32_t vl53lb_hip_reflectance_estimator_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_reflectance_estimator_set_defaults(
	struct  vl53lb_hip_refl_est_algo  *palgo);

int32_t vl53lb_hip_reflectance_estimator_set_input(
	uint32_t                           coverglass_transmission,
	struct  vl53lb_hip_refl_est_algo  *palgo);

int32_t vl53lb_hip_reflectance_estimator_start_rng_init(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hip_refl_est_algo  *palgo);

int32_t vl53lb_hip_reflectance_estimator_main(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_refl_est_algo     *palgo,
	struct  vl53lb_hap_rng_target_data   *ptgt);

#ifdef __cplusplus
}
#endif

#endif
