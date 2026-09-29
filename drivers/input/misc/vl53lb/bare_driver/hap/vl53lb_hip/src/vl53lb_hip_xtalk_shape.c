/*******************************************************************************
* @file    vl53lb_hip_xtalk_shape.c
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
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_maths_macros.h"
#include "vl53lb_maths.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_xshape_errors.h"
#include "vl53lb_hip_xtalk_shape_version.h"
#include "vl53lb_hip_xtalk_shape_internal.h"
#include "vl53lb_hip_xtalk_shape.h"

int32_t vl53lb_hip_xtalk_shape_get_version(
	struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HIP_XTALK_SHAPE_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_SHAPE_ID,
			VL53LB_HIP_XTALK_SHAPE_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)0);
		return status;
	}

	pversion->major = VL53LB_HIP_XTALK_SHAPE_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_XTALK_SHAPE_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_XTALK_SHAPE_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_XTALK_SHAPE_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_xtalk_shape_set_defaults(
	struct  vl53lb_hip_xshape_algo   *palgo)
{

	int32_t status = VL53LB_HIP_XTALK_SHAPE_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_SHAPE_ID,
			VL53LB_HIP_XTALK_SHAPE_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	palgo->cfg.leaky_init_scale_factor[0] = 4096U;
	palgo->cfg.leaky_init_scale_factor[1] = 4096U;

	return status;
}

int32_t vl53lb_hip_xtalk_shape_decode(
	struct  vl53lb_hap_algo_input          *pdevice,
	struct  vl53lb_hip_xshape_algo         *palgo,
	struct  vl53lb_hap_xtalk_shape_data    *pshape)
{

	int32_t status = VL53LB_HIP_XTALK_SHAPE_NO_ERROR;

	uint32_t  b = 0U;
	uint32_t  lut_size = 0U;

	uint32_t  leaky0 = 0U;

	uint32_t  leaky1 = 0U;

	uint32_t  y1     = 0U;

	struct  vl53lb_hap_hist_pipe_cal_xtalk_shape  *plut  = NULL;
	struct  vl53lb_hap_hist_meta_data             *pmeta = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_SHAPE_ID,
			VL53LB_HIP_XTALK_SHAPE_FUNC_ID__DECODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_SHAPE_ID,
			VL53LB_HIP_XTALK_SHAPE_FUNC_ID__DECODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pshape == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_XTALK_SHAPE_ID,
			VL53LB_HIP_XTALK_SHAPE_FUNC_ID__DECODE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	plut  = &(palgo->lut_applied);
	pmeta = &(pdevice->results.hist_meta);

	vl53lb_hip_xtalk_shape_set_lut(
		&(pdevice->cfg.xtalk_shape),
		palgo);

	vl53lb_hip_xtalk_shape_clear(
		(uint32_t)plut->lut_median_bin,
		(uint32_t)pmeta->bin_width_mm,
		pshape);

	lut_size = (uint32_t)plut->lut_size;

	for (b = 0U; b < VL53LB_DEF__SHAPE_MAX_BINS; b++) {

		if ((b < lut_size) &&
			(b < VL53LB_DEF__HIP_XTALK_SHAPE_LUT_MAX_SIZE)) {

			y1 = (uint32_t)plut->lut_data[b] << 6U;
			VL53LB_HAP_LOGD(
				"bin=%u lut_data=%u y1=%u\n",
				b,
				(uint32_t)plut->lut_data[b],
				y1);

		} else {

			if (b == lut_size) {

				leaky0 = (uint32_t)plut->leaky_init[0] << 4U;
				leaky1 = (uint32_t)plut->leaky_init[1] << 4U;

			} else {

				leaky0 =
					VL53LB_MUL_32X32_32(
						leaky0,
						(uint32_t)plut->leaky_coeff[0],
						8U);

				leaky1 =
					VL53LB_MUL_32X32_32(
						leaky1,
						(uint32_t)plut->leaky_coeff[1],
						8U);
			}

			y1 = (leaky0 + leaky1) >> 6U;

			if (y1 > VL53LB_DEF__HIP_XTALK_SHAPE_VALUE_MAX) {
				y1 = VL53LB_DEF__HIP_XTALK_SHAPE_VALUE_MAX;
				VL53LB_HAP_LOGD(
					"bin=%u leaky clipped to max=%u\n",
					b,
					y1);
			}
		}

		pshape->shape_bin_data[b] = y1;
	}

	return status;
}
