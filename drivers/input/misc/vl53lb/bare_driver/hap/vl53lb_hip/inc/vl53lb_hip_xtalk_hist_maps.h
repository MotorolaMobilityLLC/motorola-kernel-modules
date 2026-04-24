/*******************************************************************************
* @file    vl53lb_hip_xtalk_hist_maps.h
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

#ifndef __VL53LB_HIP_XTALK_HIST_MAPS_H__
#define __VL53LB_HIP_XTALK_HIST_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hip_xtalk_hist_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_xtalk_hist_algo {
	struct vl53lb_hip_xtalk_hist_rate_data  xtalk_rate;
	struct vl53lb_hip_xtalk_hist_phase_data xtalk_phase;
	struct vl53lb_hip_xtalk_hist_widen_data xtalk_widen;
};

#ifdef __cplusplus
}
#endif

#endif
