/*******************************************************************************
* @file    vl53lb_hip_xtalk_shape_internal.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_xtalk_shape_internal.h"
#include "vl53lb_hip_xshape_errors.h"

void vl53lb_hip_xtalk_shape_set_lut(
	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *plut,
	struct  vl53lb_hip_xshape_algo                *palgo)
{

	uint32_t i = 0U;
	uint32_t tmp32u = 0U;

	memcpy(
		&(palgo->lut_applied),
		plut,
		sizeof(struct vl53lb_hap_hist_pipe_cal_xtalk_shape));

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE; i++) {
		tmp32u =
			VL53LB_MUL_32X32_32(
				(uint32_t)plut->leaky_init[i],
				palgo->cfg.leaky_init_scale_factor[i],
				12U);

		palgo->lut_applied.leaky_init[i] =
			(tmp32u > 0xFFFFU) ? (uint16_t)0xFFFFU : (uint16_t)tmp32u;
	}
}

void vl53lb_hip_xtalk_shape_clear(
	const uint32_t                        median_bin,
	const uint32_t                        bin_width_mm,
	struct  vl53lb_hap_xtalk_shape_data  *pshape)
{

	memset(pshape,  0U, sizeof(struct vl53lb_hap_xtalk_shape_data));

	pshape->shape_no_of_bins = VL53LB_DEF__SHAPE_MAX_BINS;
	pshape->shape_bin_width_mm = bin_width_mm;
	pshape->shape_median_phase =
		median_bin << VL53LB_DEF__HIP_PHASE__FRAC_BITS;
	pshape->shape_median_phase += VL53LB_DEF__HIP_PHASE__ROUND;
}
