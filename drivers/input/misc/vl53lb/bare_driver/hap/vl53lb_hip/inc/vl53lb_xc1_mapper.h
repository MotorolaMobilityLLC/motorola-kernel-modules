/*******************************************************************************
* @file    vl53lb_xc1_mapper.h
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

#ifndef __VL53LB_XC1_MAPPER_H__
#define __VL53LB_XC1_MAPPER_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_xc1_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t vl53lb_xc1_xtalk_rate_char_encode(
	struct   vl53lb_xc1_rate_char_t  *pstruct,
	uint8_t                          *pbuff);

uint32_t vl53lb_xc1_xtalk_rate_char_decode(
	uint8_t                          *pbuff,
	struct   vl53lb_xc1_rate_char_t  *pstruct);

uint32_t vl53lb_xc1_xtalk_shape_char_encode(
	struct   vl53lb_xc1_shape_char_t  *pstruct,
	uint8_t                           *pbuff);

uint32_t vl53lb_xc1_xtalk_mon_char_encode(
	struct   vl53lb_xc1_mon_char_t   *pstruct,
	uint8_t                          *pbuff);

uint32_t vl53lb_xc1_xtalk_mon_char_decode(
	uint8_t                          *pbuff,
	struct   vl53lb_xc1_mon_char_t   *pstruct);

uint32_t vl53lb_xc1_xtalk_shape_char_decode(
	uint8_t                           *pbuff,
	struct   vl53lb_xc1_shape_char_t  *pstruct);

uint32_t vl53lb_xc1_xtalk_rate_cal_encode(
	struct   vl53lb_hap_hist_pipe_cal_xtalk_rate  *pstruct,
	uint8_t                                       *pbuff);

uint32_t vl53lb_xc1_xtalk_rate_cal_decode(
	uint8_t                                       *pbuff,
	struct   vl53lb_hap_hist_pipe_cal_xtalk_rate  *pstruct);

uint32_t vl53lb_xc1_xtalk_shape_cal_encode(
	struct   vl53lb_hap_hist_pipe_cal_xtalk_shape  *pstruct,
	uint8_t                                        *pbuff);

uint32_t vl53lb_xc1_xtalk_shape_cal_decode(
	uint8_t                                        *pbuff,
	struct   vl53lb_hap_hist_pipe_cal_xtalk_shape  *pstruct);

#ifdef __cplusplus
}
#endif

#endif
