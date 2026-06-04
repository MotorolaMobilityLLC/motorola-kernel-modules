/*******************************************************************************
* @file    vl53lb_hip_xtalk_monitor.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_XTALK_MONITOR_H__
#define __VL53LB_HIP_XTALK_MONITOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip_xmon_maps.h"

int32_t vl53lb_hip_xtalk_monitor_get_version(
	struct vl53lb_version   *pversion);

int32_t vl53lb_hip_xtalk_monitor_set_defaults(
	struct  vl53lb_hip_xmon_algo  *palgo);

int32_t vl53lb_hip_xtalk_monitor_set_config(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip_xmon_algo   *palgo);

int32_t vl53lb_hip_xtalk_monitor_start_rng_init(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip_xmon_algo   *palgo);

int32_t vl53lb_hip_xtalk_monitor_main(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_xmon_algo         *palgo,
	struct  vl53lb_hap_hist_data         *phist);

int32_t vl53lb_hip_xtalk_monitor_flag(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip_xmon_algo   *palgo);

#ifdef __cplusplus
}
#endif

#endif
