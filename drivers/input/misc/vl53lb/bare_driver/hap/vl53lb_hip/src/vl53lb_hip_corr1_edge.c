/*******************************************************************************
* @file    vl53lb_hip_corr1_edge.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_maths_macros.h"
#include "vl53lb_hip_maths_defs.h"
#include "vl53lb_hip_maths.h"
#include "vl53lb_hip_corr1_luts.h"
#include "vl53lb_hip_corr1_errors.h"
#include "vl53lb_hip_corr1_maths.h"
#include "vl53lb_hip_corr1_internal.h"
#include "vl53lb_hip_corr1_edge.h"

void vl53lb_hip_corr1_find_xtalk_edge_fsm_init(
	struct  vl53lb_hip_corr1_xtalk_edge_fsm  *pfsm)
{

	pfsm->state = VL53LB_HIP_CORR1_FSM_STATE__WAITING_FOR_LEADING_EDGE;
	pfsm->is_bin_valid  = 0;
	pfsm->is_edge_valid = 0;
	pfsm->start_bin     = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->end_bin       = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->edge_location = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->edge_gradient = 0U;
	pfsm->edge_snr      = 0U;
}

void vl53lb_hip_corr1_find_xtalk_edge_fsm_update(
	int32_t                                   bin,
	uint32_t                                  bin_snr,
	uint32_t                                  bin_thresh,
	uint32_t                                  edge_gradient,
	uint32_t                                  edge_snr,
	uint32_t                                  edge_thresh,
	int32_t                                   max_window,
	struct  vl53lb_hip_corr1_xtalk_edge_fsm  *pfsm)
{

	pfsm->is_bin_valid = (bin_snr >= bin_thresh) ? 1 : 0;
	pfsm->is_edge_valid = (edge_snr >= edge_thresh) ? 1 : 0;

	if (pfsm->state ==
		VL53LB_HIP_CORR1_FSM_STATE__WAITING_FOR_LEADING_EDGE) {

		if (pfsm->is_bin_valid > 0) {
			pfsm->state        = 0;
			pfsm->start_bin    = bin;
			pfsm->end_bin      = bin;

			if ((pfsm->is_edge_valid > 0) &&
					(edge_gradient > pfsm->edge_gradient)) {
				pfsm->edge_location = bin;
				pfsm->edge_gradient = edge_gradient;
				pfsm->edge_snr      = edge_snr;
			}
		}

	} else if (pfsm->state !=
			VL53LB_HIP_CORR1_FSM_STATE__FOUND_FALLING_EDGE) {

		if ((pfsm->is_bin_valid > 0) &&
				(pfsm->state < (max_window - 1))) {
			pfsm->state++;
			pfsm->end_bin = bin;

			if ((pfsm->is_edge_valid > 0) &&
					(edge_gradient > pfsm->edge_gradient)) {
				pfsm->edge_location = bin;
				pfsm->edge_gradient = edge_gradient;
				pfsm->edge_snr      = edge_snr;
			}

		} else {
			pfsm->state =
				VL53LB_HIP_CORR1_FSM_STATE__FOUND_FALLING_EDGE;
		}
	}
}

void vl53lb_hip_corr1_find_xtalk_edge(
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork,
	struct  vl53lb_hap_target_corr_data  *ptgt_corr)
{

	int32_t   b  = 0;
	int32_t   bs = (int32_t)(palgo->ip.corr_window_start);
	int32_t   be = (int32_t)(palgo->ip.corr_window_end);
	int32_t   max_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	uint32_t  edge_gradient = 0U;
	uint32_t  edge_snr = 0U;

	struct vl53lb_hip_corr1_xtalk_edge_fsm *pfsm = &(palgo->xtalk_edge_fsm);

	vl53lb_hip_corr1_find_xtalk_edge_fsm_init(pfsm);

	bs = (bs < 1) ? 1 : bs;
	be = (be >= (max_bins - 1)) ? (max_bins - 2) : be;

	pfsm->start_bin = bs;

	for (b = bs; b <= be; b++) {

		ptgt_corr->peak_location = b;
		ptgt_corr->peak_corr = pwork->corr.data[b];
		ptgt_corr->xtalk_corr = 0U;

		edge_gradient =
			(pwork->corr.data[b + 1] > pwork->corr.data[b - 1]) ?
			(pwork->corr.data[b + 1] - pwork->corr.data[b - 1]) : 0U;

		edge_snr =
			vl53lb_hip_corr1_calc_gradient_snr(
				pwork->corr.data[b - 1],
				pwork->corr.data[b + 1],
				(uint32_t)pcfg->corr_snr_wrap_safety_events);

		(void)vl53lb_hip_corr1_bin_valid(
			pcfg,
			palgo,
			ptgt_corr);

		vl53lb_hip_corr1_find_xtalk_edge_fsm_update(
			b,
			ptgt_corr->peak_snr,
			(uint32_t)pcfg->corr_snr_thresh,
			edge_gradient,
			edge_snr,
			palgo->cfg.corr_gradient_snr_thresh,
			palgo->cfg.corr_gradient_max_window,
			pfsm);

	}
}

void vl53lb_hip_corr1_xtalk_edge_status(
	struct vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct vl53lb_hap_rng_target_data   *pref_target,
	struct vl53lb_hap_xmon_edge_data    *pedge,
	struct vl53lb_hap_rng_xtalk_data    *prng_xtalk)

{

	int32_t ref_median_bin = (int32_t)pref_target->range.median_bin;
	int32_t edge_delta = pedge->edge_location - ref_median_bin;

	pedge->edge_status =
		((edge_delta >= (int32_t)pcfg->xtalk_adaptive_lower.valid) &&
		 (edge_delta <= (int32_t)pcfg->xtalk_adaptive_upper.valid)) ? 1 : 0;

	if (pedge->edge_status) {
		prng_xtalk->xtalk_monitor_location = pedge->edge_location;
		prng_xtalk->xtalk_monitor_location += (int32_t)pcfg->xtalk_adaptive_edge_offset;
		prng_xtalk->xtalk_monitor_status = 1;
	} else {
		prng_xtalk->xtalk_monitor_location = (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
		prng_xtalk->xtalk_monitor_status = 0;
	}
}
