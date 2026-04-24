/*******************************************************************************
* @file    vl53lb_results_data.h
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

#ifndef __VL53LB_HAP_COMMON_RESULTS_DATA_H__
#define __VL53LB_HAP_COMMON_RESULTS_DATA_H__

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_unions.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_results_meta_data {

	union vl53lb_hap_rng_meta_data_status_u status;

	uint8_t    error_code;

	uint8_t    warn_code;

	uint8_t    stream_count;

	uint32_t   time_stamp_start;

	uint32_t   time_stamp_end;

	uint16_t   time_stamp_freq;

	int8_t     silicon_temperature_degc_start;

	int8_t     silicon_temperature_degc_end;
};

struct vl53lb_results_xtalk_data {

	uint32_t   xtalk_monitor_mcps_per_spad;

	int32_t    xtalk_monitor_location;

	uint32_t   xtalk_applied_mcps_per_spad;

	uint32_t   xtalk_rate_fractional_bits;

	uint32_t   xtalk_updated;
};

struct vl53lb_results_common_data {

	uint32_t   rate_fractional_bits;
};

struct vl53lb_results_channel_data {

	uint32_t   system_dmax;

	uint32_t   amb_rate_mcps_per_spad;

	uint16_t   effective_spad_count;
};

struct vl53lb_results_target_data {

	uint32_t   peak_rate_mcps_per_spad;

	uint32_t   median_range_snr;

	uint32_t   median_sigma_mm;

	int32_t    median_range_mm;

	uint32_t   target_status;

	int32_t    median_range_mm_min;

	int32_t    median_range_mm_max;
};

struct vl53lb_results_targets_data {

	uint32_t   max_targets;

	uint32_t   no_of_targets;

	uint32_t   median_range_src;

	struct vl53lb_results_target_data targets[VL53LB_DEF__MAX_TARGETS_PER_ZONE];
};

struct vl53lb_results_data {

	struct vl53lb_results_meta_data meta;

	struct vl53lb_results_xtalk_data xtalk;

	struct vl53lb_results_common_data common;

	struct vl53lb_results_channel_data channel;

	struct vl53lb_results_targets_data targets;
};

#ifdef __cplusplus
}
#endif

#endif
