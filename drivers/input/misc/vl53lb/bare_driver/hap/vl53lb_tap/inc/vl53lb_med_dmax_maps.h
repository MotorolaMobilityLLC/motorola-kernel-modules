/*******************************************************************************
* @file    vl53lb_med_dmax_maps.h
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

#ifndef __VL53LB_MED_DMAX_MAPS_H__
#define __VL53LB_MED_DMAX_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_med_dmax_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_med_dmax_dev {

	struct vl53lb_med_dmax_cfg              cfg;

	struct vl53lb_med_dmax_ip               ip;

	struct vl53lb_med_dmax_ffp              ffp_tmp;

	struct vl53lb_med_dmax_dss_int          dss_int;

	struct vl53lb_med_dmax_dss_op           dss_op;

	struct vl53lb_med_dmax_wrap_int         wrap_int;

	struct vl53lb_med_dmax_amb_rate         amb_rate;

	struct vl53lb_med_dmax_amb_int          amb_int;

	struct vl53lb_med_dmax_events           events;

	struct vl53lb_med_dmax_op               op;
};

#ifdef __cplusplus
}
#endif

#endif
