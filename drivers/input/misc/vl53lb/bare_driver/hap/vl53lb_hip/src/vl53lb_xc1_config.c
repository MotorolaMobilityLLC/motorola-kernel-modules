// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/*
 * vl53lb_xc1_config.c - HAP for the VL53LB dTOF sensor.
 *
 * Copyright (c) 2026 STMicroelectronics
 *
 * This file is part of VL53LB and is dual-licensed under
 * GPL-2.0 or BSD-3-Clause, at your option.
 */

#include "vl53lb_maths.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hip_maths_defs.h"

#include "vl53lb_xc1_errors.h"
#include "vl53lb_xc1_defs.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xc1_config.h"
#include "vl53lb_hap_platform_log.h"

void vl53lb_xc1_set_ip_defaults(
	struct  vl53lb_xc1_ip_t  *pip)
{

	pip->cal__distance_mm = 2400;

	pip->cal__reflectance_pc = 1408U;
}

void vl53lb_xc1_set_cfg_defaults(
	struct  vl53lb_xc1_cfg_t  *pcfg)
{

	pcfg->cfg__mode = VL53LB_XTALK_CAL_MODE__RATE_AND_SHAPE;

	pcfg->cfg__min_valid_stream_count = 2U;

	pcfg->cfg__tol_median_range_mm = 200;

	pcfg->cfg__min_valid_cal_samples = 32U;

	pcfg->cfg__min_valid_mon_samples = 16U;

	pcfg->cfg__rate_window_end_offset = 3U;

	pcfg->cfg__rate_fractional_bits = 14U;

	pcfg->cfg__rate_scaler = 6144U;

	pcfg->cfg__rate_margin_mcps_per_spad = 0U;

	pcfg->cfg__rate_max_mcps_per_spad = 4096U;

	pcfg->cfg__rate_min_mcps_per_spad = 163U;

	pcfg->cfg__leaky_windows_mm[0] = 1600U;
	pcfg->cfg__leaky_windows_mm[1] = 3200U;

	pcfg->cfg__shape_lut_size = 6U;

	pcfg->cfg__shape_median_bin = 4U;

}
