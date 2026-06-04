/*******************************************************************************
* @file    vl53lb_hip_refl_est_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_REFL_EST_STRUCTS_H__
#define __VL53LB_HIP_REFL_EST_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_maths_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_refl_est_cfg {

	int32_t    rate_temp_gain_corr_factor;

	uint32_t   rate_ctrl_temp_comp_en;
};

struct vl53lb_hip_refl_est_ip {

	uint32_t   coverglass_transmission;
};

struct vl53lb_hip_refl_est_cal {

	int32_t    distance_mm;

	uint32_t   reflectance_pc;

	uint32_t   rate_mcps_per_spad;

	uint32_t   rate_fractional_bits;

	int32_t    silicon_temp_degc;
};

struct vl53lb_hip_refl_est_op {

	uint32_t   trans_sq_rate_scaler;

	uint32_t   cal_rate_temp_scaler;

	uint32_t   cal_rate_scaler;

	uint32_t   cal_up_shift;

	uint32_t   target_reflectance_pc;
};

#ifdef __cplusplus
}
#endif

#endif
