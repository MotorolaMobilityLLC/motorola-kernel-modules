/*******************************************************************************
* @file    vl53lb_hip_refl_est_internal.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_REFL_EST_INTERNAL_H__
#define __VL53LB_HIP_REFL_EST_INTERNAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_refl_est_maps.h"

void vl53lb_hip_refl_est_temperature_comp(
	int32_t                            silicon_temp_degc,
	int32_t                            rate_temp_gain_corr_factor,
	uint32_t                           rate_ctrl_temp_comp_en,
	uint32_t                           coverglass_transmission,
	struct  vl53lb_hip_refl_est_algo  *palgo);

void vl53lb_hip_refl_est_calc_reflectance(
	uint32_t                            tgt_rate_mcps_per_spad_uncomp,
	uint32_t                            tgt_rate_frac_bits,
	int32_t                             tgt_distance_mm,
	struct  vl53lb_hip_refl_est_algo   *palgo);

#ifdef __cplusplus
}
#endif

#endif
