/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_hip_xshape_structs.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_HIP_XSHAPE_STRUCTS_H_
#define VL53LB_HIP_XSHAPE_STRUCTS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_structs.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip_xshape_cfg {

	uint32_t   leaky_init_scale_factor[VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE];
};

#ifdef __cplusplus
}
#endif

#endif
