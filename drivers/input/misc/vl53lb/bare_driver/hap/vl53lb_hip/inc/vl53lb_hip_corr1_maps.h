/*******************************************************************************
* @file    vl53lb_hip_corr1_maps.h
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

#ifndef __VL53LB_HIP_CORR1_MAPS_H__
#define __VL53LB_HIP_CORR1_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hip_corr1_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_corr1_algo {

	struct vl53lb_hip_corr1_cfg             cfg;
	struct vl53lb_hip_corr1_filter          filter;
	struct vl53lb_hip_corr1_ip              ip;
	struct vl53lb_hip_corr1_min             min;

	struct vl53lb_hap_corr_data             shape;

	struct vl53lb_hip_corr1_xtalk_edge_fsm  xtalk_edge_fsm;
};

struct vl53lb_hip_corr1_work {

	struct vl53lb_hip_edge1_snr_data        edge_snr_data;

	struct vl53lb_hip_edge1_snr_op          edge_snr_op;

	struct vl53lb_hap_target_corr_data      tgt_corr;

	struct vl53lb_hip_corr1_widen           widen;

	struct vl53lb_hip_corr1_hist            hist;

	struct vl53lb_hap_corr_data             corr;

};

#ifdef __cplusplus
}
#endif

#endif
