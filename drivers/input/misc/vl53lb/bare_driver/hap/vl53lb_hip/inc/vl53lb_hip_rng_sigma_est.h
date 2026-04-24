/*******************************************************************************
* @file    vl53lb_hip_rng_sigma_est.h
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

#ifndef __VL53LB_HIP_RNG_SIGMA_EST_H__
#define __VL53LB_HIP_RNG_SIGMA_EST_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_rng_se_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_hip_rng_sigma_est_get_version(
	struct vl53lb_version *pversion);

int32_t vl53lb_hip_rng_sigma_est_set_config(
	uint32_t                         distance_mode,
	struct  vl53lb_hip_rng_se_algo  *palgo);

int32_t vl53lb_hip_rng_sigma_est_set_defaults(
	struct  vl53lb_hip_rng_se_algo  *palgo);

int32_t vl53lb_hip_rng_sigma_est_main(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hap_rng_target_data   *pref_tgt,
	struct  vl53lb_hap_rng_target_data   *prtn_tgt,
	struct  vl53lb_hip_rng_se_algo       *palgo);

#ifdef __cplusplus
}
#endif

#endif
