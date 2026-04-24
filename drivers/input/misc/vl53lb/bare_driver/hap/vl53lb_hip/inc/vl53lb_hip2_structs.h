/*******************************************************************************
* @file    vl53lb_hip2_structs.h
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

#ifndef __VL53LB_HIP2_STRUCTS_H__
#define __VL53LB_HIP2_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hip2_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip2_checker_cfg {

	int32_t    mode;

	int32_t    type;

	int32_t    distance_thresh_min;

	int32_t    distance_thresh_max;

	uint32_t   snr_thresh;

	uint32_t   rate_mcps_per_spad_thresh;

	uint32_t   target_status;
};

struct vl53lb_hip2_checkers_cfg {

	int32_t    max_checkers;

	int32_t    no_of_checkers;

	struct vl53lb_hip2_checker_cfg data[VL53LB_DEF__HIP2_MAX_TARGET_CHECKERS];
};

struct vl53lb_hip2_xtalk_cal_cfg {

	uint32_t   monitor_en;
};

struct vl53lb_hip2_ip_data {

	uint32_t   hip_start_rng_init_en;

	uint32_t   hip_xtalk_cal_en;
};

struct vl53lb_hip2_cfg_data {

	struct vl53lb_hip2_checkers_cfg checkers;

	struct  vl53lb_hip2_xtalk_cal_cfg xtalk_cal;
};

struct vl53lb_hip2_rate_data {

	uint32_t   rate_mcps_uncomp;

	int32_t    rate_temperature_delta;

	int32_t    rate_temperature_mult;

	int32_t    rate_temperature_scaler;

	uint32_t   rate_overall_scaler;
};

#ifdef __cplusplus
}
#endif

#endif
