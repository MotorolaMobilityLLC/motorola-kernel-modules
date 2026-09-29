/*******************************************************************************
* @file    vl53lb_hip_refl_est_internal.c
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
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_refl_est_defs.h"
#include "vl53lb_hip_refl_est_errors.h"
#include "vl53lb_hip_refl_est_internal.h"

void vl53lb_hip_refl_est_temperature_comp(
	int32_t                            silicon_temp_degc,
	int32_t                            rate_temp_gain_corr_factor,
	uint32_t                           rate_ctrl_temp_comp_en,
	uint32_t                           coverglass_transmission,
	struct  vl53lb_hip_refl_est_algo  *palgo)
{

	int32_t cal_temp_degc          = palgo->cal.silicon_temp_degc;
	int32_t rate_temperature_delta = silicon_temp_degc - cal_temp_degc;
	int32_t rate_temperature_mult = 0;
	int32_t rate_temperature_scaler =
		(int32_t)VL53LB_DEF__HIP_SCALE_FACTOR_UNITY;

	struct  vl53lb_hip_refl_est_op *pop = &(palgo->op);

	memcpy(
		&(palgo->cal_comp),

		&(palgo->cal),

		sizeof(struct vl53lb_hip_refl_est_cal));

	pop->trans_sq_rate_scaler =
		VL53LB_MUL_32X32_32(
			coverglass_transmission,
			coverglass_transmission,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	pop->cal_rate_temp_scaler = 4096U;

	if (rate_ctrl_temp_comp_en > 0U) {

		rate_temperature_mult =
			VL53LB_MULS_32X32_32(
				rate_temperature_delta,
				rate_temp_gain_corr_factor,
				0);

		rate_temperature_scaler += rate_temperature_mult;

		if (rate_temperature_scaler < VL53LB_DEF__REFL_EST_SCALE_FACTOR__MIN) {
			rate_temperature_scaler = VL53LB_DEF__REFL_EST_SCALE_FACTOR__MIN;
			VL53LB_HAP_LOGD(
				"rate_temperature_scaler clipped to %d",
				rate_temperature_scaler);
		}

		if (rate_temperature_scaler > VL53LB_DEF__REFL_EST_SCALE_FACTOR__MAX) {
			rate_temperature_scaler = VL53LB_DEF__REFL_EST_SCALE_FACTOR__MAX;
			VL53LB_HAP_LOGD(
				"rate_temperature_scaler clipped to %d",
				rate_temperature_scaler);
		}

		pop->cal_rate_temp_scaler = (uint32_t)rate_temperature_scaler;
		palgo->cal_comp.silicon_temp_degc = silicon_temp_degc;
	}

	pop->cal_rate_scaler =
		VL53LB_MUL_32X32_32(
			pop->cal_rate_temp_scaler,
			pop->trans_sq_rate_scaler,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

	palgo->cal_comp.rate_mcps_per_spad =
		VL53LB_MUL_32X32_32(
			palgo->op.cal_rate_scaler,
			palgo->cal.rate_mcps_per_spad,
			VL53LB_DEF__HIP_SCALE_FACTOR_FRAC_BITS);

}

void vl53lb_hip_refl_est_calc_reflectance(
	uint32_t                            tgt_rate_mcps_per_spad_uncomp,
	uint32_t                            tgt_rate_frac_bits,
	int32_t                             tgt_distance_mm,
	struct  vl53lb_hip_refl_est_algo   *palgo)
{
	struct  vl53lb_hip_refl_est_cal  *pcal = &(palgo->cal_comp);
	struct  vl53lb_hip_refl_est_op   *pop  = &(palgo->op);

	uint32_t cal_distance_mm = pcal->distance_mm;
	uint32_t max_tgt_dist_mm = (uint32_t)VL53LB_DEF__HIP_RANGE_MM__MAX;
	uint32_t max_cal_dist_mm = (uint32_t)VL53LB_DEF__REFL_EST_CAL_DISTANCE_MM__MAX;
	uint32_t tgt_rate = 0U;
	uint64_t tgt_rate_x_dist_sq = 0U;
	uint64_t cal_rate_x_dist_sq = 0U;
	uint64_t tgt_refl_pc = 0U;

	uint32_t tgt_dist_mm = (tgt_distance_mm > 3) ? (uint32_t)tgt_distance_mm : 4U;
	uint32_t cal_dist_mm = (cal_distance_mm > 3) ? (uint32_t)cal_distance_mm : 4U;

	if (tgt_dist_mm > max_tgt_dist_mm) {
		tgt_dist_mm = max_tgt_dist_mm;
		VL53LB_HAP_LOGD(
			"tgt_dist_mm clipped to %u", tgt_dist_mm);
	}
	if (cal_dist_mm > max_cal_dist_mm) {
		cal_dist_mm = max_cal_dist_mm;
		VL53LB_HAP_LOGD(
			"cal_dist_mm clipped to %u", cal_dist_mm);
	}

	tgt_rate =
		(tgt_rate_mcps_per_spad_uncomp > VL53LB_DEF__HIP_24B_RATE_MCPS__MAX) ?
		VL53LB_DEF__HIP_24B_RATE_MCPS__MAX :
		tgt_rate_mcps_per_spad_uncomp;

	tgt_rate_x_dist_sq = (uint64_t)tgt_rate;
	cal_rate_x_dist_sq = (uint64_t)pcal->rate_mcps_per_spad;

	tgt_rate_x_dist_sq *= (uint64_t)tgt_dist_mm;
	tgt_rate_x_dist_sq *= (uint64_t)tgt_dist_mm;
	tgt_rate_x_dist_sq *= (uint64_t)pcal->reflectance_pc;

	cal_rate_x_dist_sq *= (uint64_t)cal_dist_mm;
	cal_rate_x_dist_sq *= (uint64_t)cal_dist_mm;

	pop->cal_up_shift =
		(tgt_rate_frac_bits > pcal->rate_fractional_bits) ?
		(tgt_rate_frac_bits - pcal->rate_fractional_bits) : 0U;

	cal_rate_x_dist_sq <<= (uint64_t)pop->cal_up_shift;

	tgt_rate_x_dist_sq += (cal_rate_x_dist_sq >> 1U);

	pop->target_reflectance_pc = 0U;

	if (cal_rate_x_dist_sq > 0U) {
		tgt_refl_pc =
			VL53LB_DIV_64D64_64(
				tgt_rate_x_dist_sq,
				cal_rate_x_dist_sq);

		if (tgt_refl_pc > (uint64_t)VL53LB_DEF__TARGET_REFLECTANCE_PC__MAX) {
			tgt_refl_pc = (uint64_t)VL53LB_DEF__TARGET_REFLECTANCE_PC__MAX;
		}

		pop->target_reflectance_pc = (uint32_t)tgt_refl_pc;
	}
}
