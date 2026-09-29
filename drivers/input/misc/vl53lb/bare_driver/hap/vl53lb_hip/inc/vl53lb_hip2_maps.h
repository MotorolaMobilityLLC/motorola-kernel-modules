/*******************************************************************************
* @file    vl53lb_hip2_maps.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_HIP2_MAPS_H_
#define VL53LB_HIP2_MAPS_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip2_structs.h"
#include "vl53lb_hip_xshape_maps.h"
#include "vl53lb_hip_xtalk_hist_maps.h"
#include "vl53lb_hip_xmon_maps.h"
#include "vl53lb_hip_corr1_maps.h"
#include "vl53lb_hip_pw_hist_maps.h"
#include "vl53lb_hip_rng_se_maps.h"
#include "vl53lb_hip_refl_est_maps.h"
#include "vl53lb_hip_drf_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

struct vl53lb_hip2_algo {
	struct vl53lb_hip2_cfg_data             cfg;
	struct vl53lb_hip2_ip_data              ip;
	struct vl53lb_hap_xtalk_shape_data      shape;
	struct vl53lb_hip_xshape_algo           xshape;
	struct vl53lb_hip_xmon_algo             xmon;
	struct vl53lb_hip_corr1_algo            corr;
	struct vl53lb_hip_pw_hist_algo          pw_hist;
	struct vl53lb_hip_rng_se_algo           rng_se;
	struct vl53lb_hip_refl_est_algo         refl_est;
	struct vl53lb_hip_drf_algo              dbl_refl;
};

struct vl53lb_hip2_work {

	struct vl53lb_hap_hist_data             hist_xtalk;

	struct vl53lb_hap_hist_data             hist_xcorr;

	struct vl53lb_hap_rng_target_data       target;

	struct vl53lb_hip_xtalk_hist_algo       xtalk_hist;
	struct vl53lb_hip_corr1_work            corr;
	struct vl53lb_hip_pw_hist_work          pw_hist;

	struct vl53lb_hip2_rate_data            rate;
};

struct vl53lb_hip2_version {

	struct vl53lb_version                   hip_version;

	struct vl53lb_version                   common_version;

	struct vl53lb_version                   hip_maths_version;

	struct vl53lb_version                   hap_maths_version;

	struct vl53lb_version                   corr_gen1_version;

	struct vl53lb_version                   pw_hist_version;

	struct vl53lb_version                   rng_sigma_version;

	struct vl53lb_version                   refl_est_version;

	struct vl53lb_version                   dbl_refl_version;

	struct vl53lb_version                   xtalk_correction_version;

	struct vl53lb_version                   xtalk_shape_version;

	struct vl53lb_version                   xtalk_hist_version;

	struct vl53lb_version                   xtalk_monitor_version;

	struct vl53lb_version                   xtalk_calibration_version;
};

#ifdef __cplusplus
}
#endif

#endif
