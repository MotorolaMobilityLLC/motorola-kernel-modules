/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_xc1_checkers.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_XC1_CHECKERS_H
#define VL53LB_XC1_CHECKERS_H

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_xc1_structs.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_xc1_check_algo_config(
	uint8_t  func_id,
	struct  vl53lb_xc1_cfg_t  *pdata);

int32_t vl53lb_xc1_check_algo_input(
	uint8_t  func_id,
	struct  vl53lb_xc1_ip_t  *pdata);

int32_t vl53lb_xc1_check_algo_timing(
	uint8_t  func_id,
	struct  vl53lb_xc1_timing_t  *pdata);

int32_t vl53lb_xc1_check_device_config(
	uint8_t  func_id,
	struct  vl53lb_hap_device_cfg  *pcfg);

int32_t vl53lb_xc1_check_device_results(
	uint8_t  func_id,
	struct  vl53lb_hap_device_results  *presults);

#ifdef __cplusplus
}
#endif

#endif
