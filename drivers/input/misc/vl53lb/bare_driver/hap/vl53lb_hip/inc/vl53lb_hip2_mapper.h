/*******************************************************************************
* @file    vl53lb_hip2_mapper.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIP2_MAPPER_H_
#define _VL53LB_HIP2_MAPPER_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t vl53lb_hap_rng_xtalk_data_encode(
	struct   vl53lb_hap_rng_xtalk_data  *pstruct,
	uint8_t                             *pbuff);

uint32_t vl53lb_hap_rng_xtalk_data_decode(
	uint8_t                              *pbuff,
	struct   vl53lb_hap_rng_xtalk_data  *pstruct);

#ifdef __cplusplus
}
#endif

#endif
