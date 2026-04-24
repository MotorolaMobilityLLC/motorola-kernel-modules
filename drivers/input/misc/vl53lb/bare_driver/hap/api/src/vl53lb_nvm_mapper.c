/*******************************************************************************
* @file    vl53lb_nvm_mapper.c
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

#include "vl53lb_nvm_mapper.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_utils.h"
#include "vl53lb_hap_platform_log.h"

static inline uint32_t _decode_defect_map(
	struct vl53lb_hap_calibration_defect_map *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_calibration_dss(
	struct vl53lb_hap_calibration_dss *pstruct, uint8_t *pbuff);

static inline uint32_t _decode_calibration_offset(
	struct vl53lb_hap_calibration_offset *pstruct, uint8_t *pbuff);

uint32_t vl53lb_decode_nvm_cal(struct vl53lb_hap_device_calibration *pcal,
			       struct vl53lb_nvm_cal_dev *palgo)
{
	uint32_t index = 0U;
	uint8_t *pbuff = palgo->pbuffer;

	index += _decode_defect_map(&pcal->cal_defect_map, &pbuff[index]);

	index += _decode_calibration_dss(&pcal->cal_dss, &pbuff[index]);

	index += _decode_calibration_offset(&pcal->cal_offset, &pbuff[index]);

	return index;
}

static inline uint32_t _decode_defect_map(
	struct vl53lb_hap_calibration_defect_map *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint32_t i = 0U;

	for (i = 0U; i < VL53LB_DEF__RTN_DEFECT_MPX_SIZE; i++) {
		pstruct->rtn_mpx[i] =
			vl53lb_hap_decode_uint16(&pbuff[buff_count]);
		buff_count += 2U;
	}

	VL53LB_HAP_LOGD("Defect map byte size: %u\n", buff_count);

	return buff_count;
}

static inline uint32_t _decode_calibration_dss(
	struct vl53lb_hap_calibration_dss *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;

	pstruct->spad__aperture_rtn =
		vl53lb_hap_decode_uint8(&pbuff[buff_count]);
	buff_count += 4U;

	VL53LB_HAP_LOGD("DSS byte size: %u\n", buff_count);

	return buff_count;
}

static inline uint32_t _decode_calibration_offset(
	struct vl53lb_hap_calibration_offset *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint32_t i = 0U;

	pstruct->distance_mm =
		vl53lb_hap_decode_int16(&pbuff[buff_count]);
	buff_count += 2U;

	pstruct->reflectance_pc =
		vl53lb_hap_decode_uint16(&pbuff[buff_count]);
	buff_count += 2U;

	for (i = 0U; i < VL53LB_DEF__CAL_OFFSET__DATA_SETS; i++) {
		pstruct->effective_spad_count[i] =
			vl53lb_hap_decode_uint16(&pbuff[buff_count]);
		buff_count += 2U;
	}

	for (i = 0U; i < VL53LB_DEF__CAL_OFFSET__DATA_SETS; i++) {
		pstruct->median_range_mm[i] =
			vl53lb_hap_decode_int16(&pbuff[buff_count]);
		buff_count += 2U;
	}

	for (i = 0U; i < VL53LB_DEF__CAL_OFFSET__DATA_SETS; i++) {
		pstruct->min_range_mm[i] =
			vl53lb_hap_decode_int16(&pbuff[buff_count]);
		buff_count += 2U;
	}

	buff_count += 2U;

	for (i = 0U; i < VL53LB_DEF__CAL_OFFSET__DATA_SETS; i++) {
		pstruct->rate_mcps_per_spad[i] =
			vl53lb_hap_decode_uint24(&pbuff[buff_count]);
		buff_count += 3U;

		pstruct->rate_fractional_bits[i] =
			vl53lb_hap_decode_uint8(&pbuff[buff_count]);
		buff_count += 1U;
	}

	for (i = 0U; i < VL53LB_DEF__CAL_OFFSET__DATA_SETS; i++) {
		pstruct->silicon_temp_degc[i] =
			vl53lb_hap_decode_int8(&pbuff[buff_count]);
		buff_count += 1U;
	}

	VL53LB_HAP_LOGD("Offset byte size: %u\n", buff_count);

	return buff_count;
}
