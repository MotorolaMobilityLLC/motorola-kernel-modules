/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_xc1_config.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_XC1_CONFIG_H
#define VL53LB_XC1_CONFIG_H

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

void vl53lb_xc1_set_ip_defaults(
	struct  vl53lb_xc1_ip_t  *pip);

void vl53lb_xc1_set_cfg_defaults(
	struct  vl53lb_xc1_cfg_t  *pcfg);

#ifdef __cplusplus
}
#endif

#endif
