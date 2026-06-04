/*******************************************************************************
* @file    vl53lb_hip_refl_est_maps.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_REFL_EST_MAPS_H__
#define __VL53LB_HIP_REFL_EST_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hip_refl_est_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_refl_est_algo {

	struct vl53lb_hip_refl_est_cfg          cfg;

	struct vl53lb_hip_refl_est_ip           ip;

	struct vl53lb_hip_refl_est_cal          cal;

	struct vl53lb_hip_refl_est_cal          cal_comp;

	struct vl53lb_hip_refl_est_op           op;
};

#ifdef __cplusplus
}
#endif

#endif
