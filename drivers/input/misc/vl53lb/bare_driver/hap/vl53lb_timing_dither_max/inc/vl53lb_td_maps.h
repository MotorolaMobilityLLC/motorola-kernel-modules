/*******************************************************************************
* @file    vl53lb_td_maps.h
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

#ifndef __VL53LB_TD_MAPS_H__
#define __VL53LB_TD_MAPS_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_td_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_td_dev_t {

	struct vl53lb_td_cfg_t                  cfg;

	struct vl53lb_td_ffp_t                  ffp_tmp;

	struct vl53lb_td_timing_t               timing;

	struct vl53lb_td_distance_t             distance;

	struct vl53lb_td_int_t                  td_int;

	struct vl53lb_td_events_t               events;

	struct vl53lb_td_tmp_t                  td_tmp;

	struct vl53lb_td_op_t                   op;
};

#ifdef __cplusplus
}
#endif

#endif
