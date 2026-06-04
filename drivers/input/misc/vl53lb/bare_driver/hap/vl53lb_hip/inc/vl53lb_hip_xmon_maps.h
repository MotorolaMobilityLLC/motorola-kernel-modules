/*******************************************************************************
* @file    vl53lb_hip_xmon_maps.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HIP_XMON_MAPS_H__
#define __VL53LB_HIP_XMON_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hip_xmon_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_xmon_algo {

	struct vl53lb_hip_xmon_cfg              cfg;

	struct vl53lb_hip_xmon_ip               ip;

	struct vl53lb_hip_xmon_accum            accum;
};

#ifdef __cplusplus
}
#endif

#endif
