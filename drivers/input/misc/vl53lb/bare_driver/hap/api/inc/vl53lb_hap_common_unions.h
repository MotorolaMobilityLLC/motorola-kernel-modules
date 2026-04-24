/*******************************************************************************
* @file    vl53lb_hap_common_unions.h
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

#ifndef __VL53LB_HAP_COMMON_UNIONS_H__
#define __VL53LB_HAP_COMMON_UNIONS_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

union vl53lb_hap_mcu_debug_modes_u {
	uint8_t bytes;
	struct {

		uint8_t output_every_range : 1;

		uint8_t handshake_retime : 1;
	};
};

union vl53lb_hap_mcu_logger_enable_u {
	uint8_t bytes;
	struct {

		uint8_t enable : 1;

		uint8_t timeline_mode : 1;

		uint8_t timestamp_quantisation : 2;
	};
};

union vl53lb_hap_rdout_enables_u {
	uint8_t bytes;
	struct {

		uint8_t amb_counter_en : 1;

		uint8_t sigmap_counter_en : 1;
	};
};

union vl53lb_hap_force_min_spads_u {
	uint8_t bytes;
	struct {

		uint8_t force_min_spads : 1;

		uint8_t warn_mode : 1;
	};
};

union vl53lb_hap_sequencing_enables_u {
	uint8_t bytes;
	struct {

		uint8_t vhv_temp_cor_en : 1;

		uint8_t phase_track_en : 1;

		uint8_t dss_en : 1;

		uint8_t tint_en : 1;

		uint8_t vcsel_en : 1;

		uint8_t histogram_process_en : 1;

		uint8_t sigmap_process_en : 1;
	};
};

union vl53lb_hap_hist_mode_u {
	uint8_t bytes;
	struct {

		uint8_t mode_en : 1;

		uint8_t corr_target_select : 1;

		uint8_t corr_amb_select : 1;
	};
};

union vl53lb_hap_hist_xtalk_corr_mode_u {
	uint8_t bytes;
	struct {

		uint8_t mode_en : 1;

		uint8_t src_select : 1;

		uint8_t temp_comp_en : 1;
	};
};

union vl53lb_hap_hist_range_ctrl_u {
	uint8_t bytes;
	struct {

		uint8_t range_clip_en : 1;

		uint8_t range_offset_corr_en : 1;
	};
};

union vl53lb_hap_threshold_mode_u {
	uint8_t bytes;
	struct {

		uint8_t distance_mode : 3;

		uint8_t pk_rate_mode : 3;

		uint8_t no_distance : 1;

		uint8_t distance_select : 1;
	};
};

union vl53lb_hap_result_packet_enables_u {
	uint8_t bytes;
	struct {

		uint8_t histo_meta_data : 1;

		uint8_t rng_meta_data : 1;

		uint8_t rtn_hist_range : 1;

		uint8_t ref_hist_range : 1;

		uint8_t phase : 1;

		uint8_t sig_map : 1;
	};
};

union vl53lb_hap_sram_raw_u {
	uint8_t bytes;
	struct {

		uint8_t ref_intensity_map_data_en : 1;

		uint8_t ref_histogram_bin_data_en : 1;

		uint8_t rtn_intensity_map_data_en : 1;

		uint8_t rtn_histogram_bin_data_en : 1;

		uint8_t rtn_data_ctrl : 2;

		uint8_t spare_data_ctrl : 2;
	};
};

union vl53lb_hap_htol_config_u {
	uint8_t bytes;
	struct {

		uint8_t skip_thermal_check : 1;

		uint8_t threshold_toggle_en : 1;
	};
};

union vl53lb_hap_rng_meta_data_status_u {
	uint8_t bytes;
	struct {

		uint8_t boot_complete : 1;

		uint8_t error_flag : 1;

		uint8_t result_rdy : 1;

		uint8_t cp_collapse : 1;

		uint8_t boot_patch_complete : 1;

		uint8_t warning_flag : 1;
	};
};

union vl53lb_adaptive_xtalk_lower_u {
	int8_t bytes;
	struct {

		int8_t valid : 4;
	};
};

union vl53lb_adaptive_xtalk_upper_u {
	int8_t bytes;
	struct {

		int8_t valid : 4;
	};
};

union vl53lb_hist_pipe_pw_hist_search_start_u {
	int8_t bytes;
	struct {

		int8_t offset : 5;
	};
};

union vl53lb_hist_pipe_pw_hist_search_end_u {
	int8_t bytes;
	struct {

		int8_t offset : 5;
	};
};

union vl53lb_hist_pipe_pw_hist_window_start_u {
	int8_t bytes;
	struct {

		int8_t offset : 5;
	};
};

union vl53lb_hist_pipe_pw_hist_window_end_u {
	int8_t bytes;
	struct {

		int8_t offset : 5;
	};
};

#ifdef __cplusplus
}
#endif

#endif
