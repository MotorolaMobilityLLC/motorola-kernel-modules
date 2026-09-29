/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_hip_xmon_defs.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_HIP_XMON_DEFS_H_
#define VL53LB_HIP_XMON_DEFS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_DEF__HIP_XMON__CHANGE_MAX_SAMPLES__MIN \
	((uint32_t) 1U)
#define VL53LB_DEF__HIP_XMON__CHANGE_MAX_SAMPLES__MAX \
	((uint32_t) 128U)

#ifdef __cplusplus
}
#endif

#endif
