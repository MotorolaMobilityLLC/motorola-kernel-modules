/*******************************************************************************
* @file    vl53lb_hip_rng_se_maps.h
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

#ifndef __VL53LB_HIP_RNG_SE_MAPS_H__
#define __VL53LB_HIP_RNG_SE_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hip_rng_se_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_rng_se_algo {

	struct vl53lb_hip_rng_se_cfg            cfg;

	struct vl53lb_hip_rng_se_ffp            ffp_tmp;

	struct vl53lb_hip_rng_se_int            se_int;

	struct vl53lb_hip_rng_se_op             op;
};

#ifdef __cplusplus
}
#endif

#endif
