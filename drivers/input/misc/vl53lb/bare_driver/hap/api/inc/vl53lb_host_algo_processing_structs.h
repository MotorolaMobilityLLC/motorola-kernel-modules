/*******************************************************************************
* @file    vl53lb_host_algo_processing_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_HOST_ALGO_PROCESSING_STRUCTS_H__
#define __VL53LB_HOST_ALGO_PROCESSING_STRUCTS_H__

#include "vl53lb_hap_common_maps.h"
#include "vl53lb_cm_structs.h"
#include "vl53lb_rpm_structs.h"
#include "vl53lb_nvm_mapper_structs.h"
#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED
#include "vl53lb_td_maps.h"
#endif

#include "vl53lb_hip2_maps.h"
#include "vl53lb_xc1_maps.h"
#include "vl53lb_target_algo_processing_structs.h"

#ifdef __cplusplus
extern "C"
{
#endif

struct vl53lb_host_algo_processing_dev {

	uint32_t hap_init;

	uint32_t config_enables;

	uint32_t results_filter;

	uint32_t coverglass_transmission;

	struct vl53lb_hap_algo_input input;

	struct vl53lb_cm_dev config_mapper_dev;

	struct vl53lb_nvm_cal_dev nvm_mapper_dev;

	struct vl53lb_rpm_dev range_packet_mapper_dev;
#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED

	struct vl53lb_td_dev_t tdither_dev;
#endif

	struct vl53lb_hip2_algo hip_algo_dev;

	struct  vl53lb_hip2_work hip_work;

	struct vl53lb_target_algo_processing_dev tap_algo_dev;
};

struct vl53lb_host_algo_processing_calibration_data {

	struct vl53lb_xc1_algo cal_data;

	uint32_t rate_fractional_bits;

	uint32_t rate_scaler;

	uint32_t rate_margin_mcps_per_spad;

	uint32_t rate_max_mcps_per_spad;

	uint32_t rate_min_mcps_per_spad;

	uint32_t min_valid_cal_samples;

	uint32_t min_valid_mon_samples;

	uint32_t cal_init;

	uint32_t values_set;

	uint32_t data_enabled;
};

struct vl53lb_host_algo_processing_versions {

	struct vl53lb_version hap_version;

	struct vl53lb_version maths_version;

	struct vl53lb_version common_version;

	struct vl53lb_version rpm_version;

	struct vl53lb_version cm_version;

	struct vl53lb_version nvm_mapper_version;
#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED

	struct vl53lb_version tdither_version;
#endif

	struct vl53lb_hip2_version hip_version;

	struct vl53lb_target_algo_processing_versions tap_versions;
};

#ifdef VL53LB_TIMING_DITHER_MAX_ENABLED

struct vl53lb_host_algo_processing_timing_dev {

	uint16_t ranging_rate;

	uint32_t integration_time;

	uint8_t tdither_max;
};
#endif

typedef char vl53lb_targets_per_zone_check[
	(VL53LB_TARGETS_PER_ZONE <= VL53LB_DEF__MAX_TARGETS_PER_ZONE) ? 1 : -1];

#ifdef __cplusplus
}
#endif
#endif
