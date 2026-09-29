/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_hip_xshape_maps.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_HIP_XSHAPE_MAPS_H_
#define VL53LB_HIP_XSHAPE_MAPS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hip_xshape_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_xshape_algo {

	struct vl53lb_hip_xshape_cfg            cfg;

	struct vl53lb_hap_hist_pipe_cal_xtalk_shape lut_applied;
};

#ifdef __cplusplus
}
#endif

#endif
