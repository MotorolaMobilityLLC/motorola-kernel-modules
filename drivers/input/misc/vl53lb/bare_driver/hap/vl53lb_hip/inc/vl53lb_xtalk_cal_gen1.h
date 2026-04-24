/*******************************************************************************
* @file    vl53lb_xtalk_cal_gen1.h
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

#ifndef __VL53LB_XTALK_CAL_GEN1_H__
#define __VL53LB_XTALK_CAL_GEN1_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_xc1_get_version(
	struct vl53lb_version *pversion);

int32_t vl53lb_xc1_set_defaults(
		struct  vl53lb_xc1_algo  *palgo);

int32_t vl53lb_xc1_set_mode(
	uint32_t                  xtalk_cal__mode,
	struct  vl53lb_xc1_algo  *palgo);

int32_t vl53lb_xc1_set_input(
	int16_t                   cal_distance_mm,
	uint16_t                  cal_reflectance_pc,
	struct  vl53lb_xc1_algo  *palgo);

int32_t vl53lb_xc1_set_min_valid_samples(
	uint32_t                  cfg__min_valid_cal_samples,
	uint32_t                  cfg__min_valid_mon_samples,
	struct  vl53lb_xc1_algo  *palgo);

int32_t vl53lb_xc1_set_xtalk_margin(
	uint32_t                  cfg__rate_fractional_bits,
	uint32_t                  cfg__rate_scaler,
	uint32_t                  cfg__rate_margin_mcps_per_spad,
	uint32_t                  cfg__rate_max_mcps_per_spad,
	uint32_t                  cfg__rate_min_mcps_per_spad,
	struct  vl53lb_xc1_algo  *palgo);

int32_t vl53lb_xtalk_cal_gen1_init(
	struct  vl53lb_xc1_algo            *palgo);

int32_t vl53lb_xtalk_cal_gen1_update(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_algo           *palgo);

int32_t vl53lb_xtalk_cal_gen1_monitor_update(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_algo           *palgo);

int32_t vl53lb_xtalk_cal_gen1_fini(
	struct  vl53lb_xc1_algo            *palgo);

int32_t vl53lb_xtalk_cal_gen1_monitor_fini(
	struct  vl53lb_xc1_algo            *palgo);

int32_t vl53lb_xtalk_cal_gen1_lut(
	struct  vl53lb_xc1_algo           *palgo);

int32_t vl53lb_xtalk_cal_gen1_copy(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_xc1_algo           *palgo);

uint32_t vl53lb_xc1_calc_char_buffer_size(
	uint32_t data_en);

int32_t vl53lb_xc1_char_data_encode_buffer(
	uint32_t                   data_enables,
	struct  vl53lb_xc1_algo   *palgo,
	uint8_t                   *pbuff,
	uint32_t                   buff_size);

int32_t vl53lb_xc1_char_data_decode_buffer(
	uint32_t                   data_enables,
	uint8_t                   *pbuff,
	uint32_t                   buff_size,
	struct  vl53lb_xc1_algo   *palgo);

uint32_t vl53lb_xc1_calc_cal_buffer_size(
	uint32_t data_en);

int32_t vl53lb_xc1_cal_data_encode_buffer(
	uint32_t                   data_en,
	struct  vl53lb_xc1_algo   *palgo,
	uint8_t                   *pbuff,
	uint32_t                   buff_size);

int32_t vl53lb_xc1_cal_data_decode_buffer(
	uint32_t                   data_en,
	uint8_t                   *pbuff,
	uint32_t                   buff_size,
	struct  vl53lb_xc1_algo   *palgo);

#ifdef __cplusplus
}
#endif

#endif
