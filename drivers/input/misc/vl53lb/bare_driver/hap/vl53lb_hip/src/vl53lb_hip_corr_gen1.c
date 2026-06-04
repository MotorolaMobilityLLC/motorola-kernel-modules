/*******************************************************************************
* @file    vl53lb_hip_corr_gen1.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_corr1_errors.h"
#include "vl53lb_hip_corr1_luts.h"
#include "vl53lb_hip_corr1_version.h"
#include "vl53lb_hip_corr1_internal.h"
#include "vl53lb_hip_corr1_edge.h"
#include "vl53lb_hip_corr_gen1.h"

int32_t vl53lb_hip_corr_gen1_get_version(
		struct vl53lb_version   *pversion)
{

	int32_t status = VL53LB_HIP_CORR1_NO_ERROR;

	if (pversion == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__GET_VERSION,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	pversion->major = VL53LB_HIP_CORR1_DEF__VERSION__MAJOR;
	pversion->minor = VL53LB_HIP_CORR1_DEF__VERSION__MINOR;
	pversion->build = VL53LB_HIP_CORR1_DEF__VERSION__BUILD;
	pversion->revision = VL53LB_HIP_CORR1_DEF__VERSION__REVISION;

	return status;
}

int32_t vl53lb_hip_corr_gen1_set_defaults(
	struct  vl53lb_hip_corr1_algo   *palgo)
{

	int32_t status = VL53LB_HIP_CORR1_NO_ERROR;

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__SET_DEFAULTS,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	palgo->cfg.corr_rectangular_pulse_en = 0U;
	palgo->cfg.corr_shape_peak_location  = 12;
	palgo->cfg.corr_shape_widen_left     = 128U;

	palgo->cfg.corr_shape_widen_right    = 128U;

	palgo->cfg.corr_peak_sigma_coeff     = 2U << 4U;

	palgo->cfg.corr_gradient_snr_thresh  = 0U << 4U;

	palgo->cfg.corr_gradient_max_window  = 3;

	return status;
}

int32_t vl53lb_hip_corr_gen1_start_rng_init(
	struct  vl53lb_hap_algo_input        *pdevice,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork)
{

	int32_t  status    = VL53LB_HIP_CORR1_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__START_RNG_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	vl53lb_hip_corr1_init_coeffs(
		&(pdevice->cfg.hist_pipe_cfg),
		palgo);

	vl53lb_hip_corr1_clear_work_peak(pwork);
	vl53lb_hip_corr1_clear_results(&(pdevice->results));

	vl53lb_hip_corr1_shape_init(
		pdevice->results.cfg_meta.distance_mode,
		palgo->cfg.corr_rectangular_pulse_en,
		palgo->filter.latency,
		&(pwork->hist));

	vl53lb_hip_corr1_filter(
		0,
		(pwork->hist.no_of_bins - 1),
		0U,
		&(pwork->hist),
		&(palgo->filter),
		&(pwork->corr));

	vl53lb_hip_corr1_widen_and_shift(
		&(pwork->corr),
		&(palgo->cfg),
		&(pwork->widen),
		&(palgo->shape));

	return status;
}

int32_t vl53lb_hip_corr_gen1_min_value(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork)
{

	int32_t  status    = VL53LB_HIP_CORR1_NO_ERROR;
	uint8_t  hist_type = VL53LB_HIST_TYPE__INVALID;
	struct   vl53lb_hap_hist_pipe_cfg   *pcfg = NULL;
	struct   vl53lb_hap_xmon_edge_data  *pedge = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__MIN_VALUE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (phist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__MIN_VALUE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__MIN_VALUE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__MIN_VALUE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	pcfg = &(pdevice->cfg.hist_pipe_cfg);
	pedge = &(pdevice->results.xmon_edge);
	hist_type = phist->channel.hist__type;

	vl53lb_hip_corr1_init_default(
		hist_type,
		pcfg,
		palgo);

	palgo->ip.corr_ctrl_xtalk_en = 0U;

	vl53lb_hip_corr1_clear_xmon_edge(pedge);

	vl53lb_hip_corr1_clear_work_peak(pwork);
	vl53lb_hip_corr1_clear_results(&(pdevice->results));

	vl53lb_hip_corr1_padded_hist(
		phist,
		&(palgo->filter),
		&(pwork->hist));

	vl53lb_hip_corr1_filter(
		palgo->ip.corr_window_start,
		palgo->ip.corr_window_end,
		palgo->ip.corr_amb,
		&(pwork->hist),
		&(palgo->filter),
		&(pwork->corr));

	vl53lb_hip_corr1_filter_init(palgo, pwork);
	vl53lb_hip_corr1_filter_min(palgo, pwork);

	 if (pcfg->hist_mode.corr_amb_select ==
			VL53LB_HIP_CFG_AMBIENT_SEL__CORR_MIN &&
			palgo->min.corr_min > palgo->min.corr_init) {
		palgo->min.corr_amb = palgo->min.corr_min;
		VL53LB_HAP_LOGD(
			"Next amb from corr min %u\n",
			palgo->min.corr_amb);
	} else {
		palgo->min.corr_amb = palgo->min.corr_init;
		VL53LB_HAP_LOGD(
			"Next amb from corr init %u\n",
			palgo->min.corr_amb);
	}

	palgo->ip.corr_amb = palgo->min.corr_amb;
	pwork->corr.amb = palgo->ip.corr_amb;

	memcpy(
		&(pdevice->results.corr),

		&(pwork->corr),

		sizeof(struct vl53lb_hap_corr_data));

	return status;
}

int32_t vl53lb_hip_corr_gen1_xtalk_edge(
	struct  vl53lb_hap_hist_data      *phist,
	struct  vl53lb_hap_hist_data      *pxtalk,
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork)
{

	int32_t  status   = VL53LB_HIP_CORR1_NO_ERROR;

	struct vl53lb_hap_xmon_edge_data  *pedge = NULL;

	if (phist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__XTALK_EDGE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (pxtalk == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__XTALK_EDGE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__XTALK_EDGE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__XTALK_EDGE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__XTALK_EDGE,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)5);
		return status;
	}

	pedge = &(pdevice->results.xmon_edge);

	vl53lb_hip_corr1_init_xtalk_edge(
		&(pdevice->cfg.hist_pipe_cfg),
		palgo);

	vl53lb_hip_corr1_find_xtalk_edge_fsm_init(&(palgo->xtalk_edge_fsm));
	vl53lb_hip_corr1_clear_xmon_edge(pedge);

	vl53lb_hip_corr1_find_xtalk_edge(
		&(pdevice->cfg.hist_pipe_cfg),
		palgo,
		pwork,
		&(pwork->tgt_corr));

	pedge->edge_location = palgo->xtalk_edge_fsm.edge_location;
	pedge->edge_snr      = palgo->xtalk_edge_fsm.edge_snr;

	return status;
}

int32_t vl53lb_hip_corr_gen1_peak_init(
	struct  vl53lb_hap_algo_input     *pdevice,
	struct  vl53lb_hap_hist_data      *phist,
	struct  vl53lb_hap_hist_data      *pxtalk,
	struct  vl53lb_hip_corr1_algo     *palgo,
	struct  vl53lb_hip_corr1_work     *pwork)
{

	int32_t  status    = VL53LB_HIP_CORR1_NO_ERROR;
	uint8_t  hist_type = VL53LB_HIST_TYPE__INVALID;
	struct   vl53lb_hap_hist_pipe_cfg  *pcfg = NULL;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (phist == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_INIT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	pcfg = &(pdevice->cfg.hist_pipe_cfg);
	hist_type = phist->channel.hist__type;

	vl53lb_hip_corr1_clear_work_peak(pwork);
	vl53lb_hip_corr1_clear_results(&(pdevice->results));

	vl53lb_hip_corr1_init_default(
		hist_type,
		pcfg,
		palgo);

	 vl53lb_hip_corr1_padded_hist(
		phist,
		&(palgo->filter),
		&(pwork->hist));

	vl53lb_hip_corr1_filter(
		palgo->ip.corr_window_start,
		palgo->ip.corr_window_end,
		palgo->ip.corr_amb,
		&(pwork->hist),
		&(palgo->filter),
		&(pwork->corr));

	if ((pxtalk == NULL) || (palgo->ip.corr_ctrl_xtalk_en == 0U)) {
		palgo->ip.corr_ctrl_xtalk_en = 0U;
		memset(
			&(pwork->hist),
			0U,
			sizeof(struct vl53lb_hip_corr1_hist));
	} else {
		vl53lb_hip_corr1_padded_hist(
			pxtalk,
			&(palgo->filter),
			&(pwork->hist));
	}

	memcpy(
		&(pdevice->results.corr),

		&(pwork->corr),

		sizeof(struct vl53lb_hap_corr_data));

	return status;
}

int32_t vl53lb_hip_corr_gen1_peak_finder(
	struct  vl53lb_hap_algo_input      *pdevice,
	struct  vl53lb_hip_corr1_algo      *palgo,
	struct  vl53lb_hip_corr1_work      *pwork,
	struct  vl53lb_hap_rng_target_data *ptgt)
{

	int32_t  status = VL53LB_HIP_CORR1_NO_ERROR;

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_FINDER,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_FINDER,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_FINDER,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (ptgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_FINDER,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)4);
		return status;
	}

	vl53lb_hip_corr1_clear_target(ptgt);

	(void)vl53lb_hip_corr1_find_peak(
		&(pdevice->cfg.hist_pipe_cfg),
		palgo,
		pwork,
		ptgt);

	return status;
}

int32_t vl53lb_hip_corr_gen1_peak_subtract(
	struct  vl53lb_hap_rng_target_data  *ptgt,
	struct  vl53lb_hip_corr1_algo       *palgo,
	struct  vl53lb_hip_corr1_work       *pwork)
{

	int32_t status = VL53LB_HIP_CORR1_NO_ERROR;
	int32_t b = 0;
	int32_t s = 0;
	int32_t  delta = 0;
	int32_t  corr_no_of_bins  = 0;
	int32_t  shape_no_of_bins = 0;
	uint32_t shape_scaler  = 0U;

	uint64_t tmp64u0 = 0U;
	uint32_t tmp32u0 = 0U;

	if (ptgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_SUBTRACT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
		return status;
	}

	if (palgo == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_SUBTRACT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
		return status;
	}

	if (pwork == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_SUBTRACT,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)3);
		return status;
	}

	if (palgo->shape.peak_corr == 0U) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__PEAK_SUBTRACT,
			(uint8_t)VL53LB_HAP_INVALID_ALGO_INPUT_PARM,
			(uint8_t)4);
		return status;
	}

	if (ptgt->corr.peak_status == 0) {
		VL53LB_HAP_LOGD(
			"No valid peak found - skipping\n");
		return 0;
	}

	shape_scaler =
		vl53lb_hip_corr1_shape_scale_factor(
			&(palgo->cfg),
			&(palgo->shape),
			&(ptgt->corr));

	shape_no_of_bins = (int32_t)palgo->shape.no_of_bins;
	corr_no_of_bins = (int32_t)pwork->corr.no_of_bins;
	delta = palgo->shape.peak_location - ptgt->corr.peak_location;

	for (b = 0; ((b < corr_no_of_bins) &&
		(b < (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS)); b++) {

		s = b + delta;

		if ((s >= 0) && (s < shape_no_of_bins)) {

			tmp64u0 =
				VL53LB_MUL_32X32_64(
					palgo->shape.data[s],
					shape_scaler);
			tmp64u0 >>= 16U;

			if (tmp64u0 > (uint64_t)VL53LB_DEF__HIP_CORR_OP_DATA_MAX) {
				tmp64u0 = (uint64_t)VL53LB_DEF__HIP_CORR_OP_DATA_MAX;
				VL53LB_HAP_LOGD(
					"Clip shape to max at index %d\n", b);
			}

			tmp32u0 = (uint32_t)tmp64u0;

			if (pwork->corr.data[b] > tmp32u0) {
				pwork->corr.data[b] -= tmp32u0;
				VL53LB_HAP_LOGD(
					"Subtracted shape from corr at index %d\n",
					b);
			} else {
				pwork->corr.data[b] = 0U;
			}
		}
	}

	return status;
}

int32_t vl53lb_hip_corr_gen1_save_target(
	struct  vl53lb_hap_rng_target_data  *pnew_tgt,
	struct  vl53lb_hap_algo_input       *pdevice)
{

	int32_t  status = VL53LB_HIP_CORR1_NO_ERROR;
	uint8_t  target_order = 0U;
	struct   vl53lb_hap_rng_targets_data *ptgts = NULL;

	if (pnew_tgt == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__SAVE_TARGET,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)1);
	   return status;
	}

	if (pdevice == NULL) {
		status = vl53lb_hap_error_handler(
			VL53LB_HIP_ALGO_CORR_GEN1_ID,
			VL53LB_HIP_CORR1_FUNC_ID__SAVE_TARGET,
			(uint8_t)VL53LB_HAP_NULL_PTR,
			(uint8_t)2);
	   return status;
	}

	ptgts = &(pdevice->results.rtn_targets);

	target_order =
		pdevice->cfg.hist_pipe_cfg.hist_mode.corr_target_select;

	if (target_order == VL53LB_HIP_CFG_TARGET_SEL__CLOSEST) {

		vl53lb_hip_corr1_save_target_closest_first_order(
			pnew_tgt,
			ptgts);

		VL53LB_HAP_LOGD(
			"Saved target in closest first order\n");

	} else {

		vl53lb_hip_corr1_save_target_strongest_first_order(
			pnew_tgt,
			ptgts);

	}

	return status;
}
