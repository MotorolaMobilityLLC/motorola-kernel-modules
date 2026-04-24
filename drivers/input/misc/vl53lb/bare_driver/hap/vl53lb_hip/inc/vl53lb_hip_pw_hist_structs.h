/*******************************************************************************
* @file    vl53lb_hip_pw_hist_structs.h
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

#ifndef __VL53LB_HIP_PW_HIST_STRUCTS_H__
#define __VL53LB_HIP_PW_HIST_STRUCTS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_pw_hist_ip {

	uint32_t   pw_hist_ctrl_xtalk_en;

	int32_t    pw_hist_latency;
};

struct vl53lb_hip_pw_hist_data {

	int32_t    pw_hist_filtered[VL53LB_DEF__HIP_HIST_MAX_BINS];

	int32_t    pw_hist_filta0;

	int32_t    pw_hist_filta1;

	uint32_t   pw_hist_amb_events_frac;
};

#ifdef __cplusplus
}
#endif

#endif
