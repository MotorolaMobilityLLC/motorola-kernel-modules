/*******************************************************************************
* @file    vl53lb_hip2_base.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIP2_BASE_H_
#define _VL53LB_HIP2_BASE_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip2_maps.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_hip2_start_rng_init(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_hip2_work       *pwork,
	struct  vl53lb_xc1_algo        *pcal);

int32_t vl53lb_hip2_target_processing(
	uint32_t                             hist__type,
	uint32_t                             cal_select,
	struct  vl53lb_hap_algo_input       *pdevice,
	struct  vl53lb_hap_hist_data        *phist,
	struct  vl53lb_hip2_algo            *palgo,
	struct  vl53lb_hip2_work            *pwork,
	struct  vl53lb_hap_rng_target_data  *ptarget);

int32_t vl53lb_hip2_base(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hap_hist_data   *phist,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_hip2_work       *pwork);

#ifdef __cplusplus
}
#endif

#endif
