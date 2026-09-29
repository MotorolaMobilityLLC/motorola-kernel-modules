/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/*
 * vl53lb_hip_xshape_errors.h - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#ifndef VL53LB_HIP_XSHAPE_ERRORS_H_
#define VL53LB_HIP_XSHAPE_ERRORS_H_

#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_HIP_XTALK_SHAPE_NO_ERROR \
	((uint32_t) VL53LB_HAP_NO_ERR)

#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__INVALID \
	((uint8_t) 0U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__GET_VERSION \
	((uint8_t) 1U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__SET_DEFAULTS \
	((uint8_t) 2U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__SET_INPUT \
	((uint8_t) 3U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__GENERIC_INIT \
	((uint8_t) 4U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__DECODE \
	((uint8_t) 5U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__WIDEN_AND_SHIFT \
	((uint8_t) 6U)
#define VL53LB_HIP_XTALK_SHAPE_FUNC_ID__MAIN \
	((uint8_t) 7U)

#ifdef __cplusplus
}
#endif

#endif
