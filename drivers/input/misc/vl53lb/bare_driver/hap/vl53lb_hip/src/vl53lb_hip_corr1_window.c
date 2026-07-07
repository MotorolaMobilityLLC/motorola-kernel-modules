/*******************************************************************************
* @file    vl53lb_hip_corr1_window.c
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
#include "vl53lb_hip_corr1_window.h"

void vl53lb_hip_corr1_find_xtalk_window_fsm_init(
	struct  vl53lb_hap_xmon_window_data  *pfsm)
{

	pfsm->state = VL53LB_HIP_CORR1_FSM_STATE__WAITING_FOR_LEADING_EDGE;
	pfsm->thresh_events  = 0U;
	pfsm->thresh_snr     = 0U;
	pfsm->is_bin_valid   = 0;
	pfsm->start_bin      = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->end_bin        = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->width_bins     = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->peak_location  = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->peak_events    = 0U;
	pfsm->peak_snr       = 0U;
	pfsm->xmon_location  = VL53LB_DEF__HIP_INVALID_BIN_LOCATION;
	pfsm->xmon_events    = 0U;
	pfsm->xmon_snr       = 0U;
}

void vl53lb_hip_corr1_find_xtalk_window_fsm_update(
	int32_t                               bin,
	uint32_t                              bin_events,
	uint32_t                              bin_snr,
	uint32_t                              thresh_events,
	uint32_t                              thresh_snr,
	int32_t                               xmon_location,
	int32_t                               max_window,
	struct  vl53lb_hap_xmon_window_data  *pfsm)
{

	int32_t is_snr_valid = 0;
	int32_t is_events_valid = 0;

	pfsm->thresh_snr     = thresh_snr;
	pfsm->thresh_events  = thresh_events;

	is_snr_valid = (bin_snr >= thresh_snr) ? 1 : 0;
	is_events_valid = (bin_events >= thresh_events) ? 1 : 0;
	pfsm->is_bin_valid = (is_snr_valid && is_events_valid) ? 1 : 0;

	if (pfsm->state ==
		VL53LB_HIP_CORR1_FSM_STATE__WAITING_FOR_LEADING_EDGE) {

		if (pfsm->is_bin_valid > 0) {
			pfsm->state        = 0;
			pfsm->start_bin    = bin;
			pfsm->end_bin      = bin;
			pfsm->width_bins   = 1;

			if (bin_events > pfsm->peak_events) {
				pfsm->peak_location = bin;
				pfsm->peak_events   = bin_events;
				pfsm->peak_snr      = bin_snr;
			}

			if (bin == xmon_location) {
				pfsm->xmon_location = xmon_location;
				pfsm->xmon_events   = bin_events;
				pfsm->xmon_snr      = bin_snr;
			}
		}

	} else if (pfsm->state !=
			VL53LB_HIP_CORR1_FSM_STATE__FOUND_FALLING_EDGE) {

		if ((pfsm->is_bin_valid > 0) &&
				(pfsm->state < (max_window - 1))) {
			pfsm->state++;
			pfsm->end_bin = bin;
			pfsm->width_bins = (bin + 1) - pfsm->start_bin;

			if (bin_events > pfsm->peak_events) {
				pfsm->peak_location = bin;
				pfsm->peak_events   = bin_events;
				pfsm->peak_snr      = bin_snr;
			}

			if (bin == xmon_location) {
				pfsm->xmon_location = xmon_location;
				pfsm->xmon_events   = bin_events;
				pfsm->xmon_snr      = bin_snr;
			}

		} else {
			pfsm->state =
				VL53LB_HIP_CORR1_FSM_STATE__FOUND_FALLING_EDGE;
		}
	}
}

void vl53lb_hip_corr1_find_xtalk_window(
	uint32_t                              thresh_events,
	int32_t                               xmon_location,
	struct  vl53lb_hap_hist_data         *phist,
	struct  vl53lb_hap_hist_pipe_cfg     *pcfg,
	struct  vl53lb_hip_corr1_algo        *palgo,
	struct  vl53lb_hip_corr1_work        *pwork,
	struct  vl53lb_hap_rng_target_data   *ptgt_xmon,
	struct  vl53lb_hap_xmon_window_data  *pfsm)
{
	int32_t   b  = 0;
	int32_t   bs = (int32_t)(palgo->ip.corr_window_start);
	int32_t   be = (int32_t)(palgo->ip.corr_window_end);
	int32_t   max_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	struct  vl53lb_hap_target_corr_data  *ptgt_corr = &(ptgt_xmon->corr);

	vl53lb_hip_corr1_find_xtalk_window_fsm_init(pfsm);

	bs = (bs < 1) ? 1 : bs;
	be = (be >= (max_bins - 1)) ? (max_bins - 2) : be;

	pfsm->start_bin = bs;

	for (b = bs; b <= be; b++) {

		ptgt_corr->peak_location = b;
		ptgt_corr->peak_corr = pwork->corr.data[b];
		ptgt_corr->xtalk_corr = 0U;

		(void)vl53lb_hip_corr1_bin_valid(
			pcfg,
			palgo,
			ptgt_corr);

		vl53lb_hip_corr1_find_xtalk_window_fsm_update(
			b,
			phist->events.hist__bin_events[b],
			ptgt_corr->peak_snr,
			thresh_events,
			pcfg->corr_snr_thresh,
			xmon_location,
			palgo->cfg.corr_window_max_size,
			pfsm);
	}

	vl53lb_hip_corr1_clear_target(ptgt_xmon);

	if (pfsm->peak_location != (int32_t)VL53LB_DEF__HIP_INVALID_BIN_LOCATION) {
		ptgt_xmon->corr.peak_location = pfsm->peak_location;
		ptgt_xmon->corr.peak_corr     = pwork->corr.data[pfsm->peak_location];
		ptgt_xmon->corr.peak_snr      = pfsm->peak_snr;
		ptgt_xmon->corr.peak_status   = 1U;
	}

}
