/*******************************************************************************
* @file    vl53lb_hip_pw_hist_maps.h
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

#ifndef __VL53LB_HIP_PW_HIST_MAPS_H__
#define __VL53LB_HIP_PW_HIST_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hip_pw_hist_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_pw_hist_algo {
	struct vl53lb_hip_pw_hist_ip            ip;
	struct vl53lb_hap_target_window_data    window;
};

struct vl53lb_hip_pw_hist_work {
	struct vl53lb_hip_pw_hist_data          data;
};

#ifdef __cplusplus
}
#endif

#endif
