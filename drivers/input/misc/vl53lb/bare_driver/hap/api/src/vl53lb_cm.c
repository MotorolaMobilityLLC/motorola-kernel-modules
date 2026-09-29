/*******************************************************************************
* @file    vl53lb_cm.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#include "vl53lb_cm.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_utils.h"

static inline uint32_t _decode_mcu(
	struct vl53lb_hap_mcu_debug *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_ana(
	struct vl53lb_hap_ana_delays *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_rdout(
	struct vl53lb_hap_rdout *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_phase_cfg(
	struct vl53lb_hap_phase_cfg *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_vcsel_timing(
	struct vl53lb_hap_vcsel_timing *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_cp_collapse(
	struct vl53lb_hap_cp_collapse *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_sequencing_enables(
	struct vl53lb_hap_sequencing_enables *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_hist_pipe_cfg(
	struct vl53lb_hap_hist_pipe_cfg *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_hist_pipe_cal_xtalk_rate(
	struct vl53lb_hap_hist_pipe_cal_xtalk_rate *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_hist_pipe_cal_xtalk_shape(
	struct vl53lb_hap_hist_pipe_cal_xtalk_shape *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_sequencing_options(
	struct vl53lb_hap_sequencing_options *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_vhv(
	struct vl53lb_hap_vhv *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_ref_threshold(
	struct vl53lb_hap_ref_threshold *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_dss(
	struct vl53lb_hap_dss *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_phasecal(
	struct vl53lb_hap_phasecal *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_notification(
	struct vl53lb_hap_notification *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_threshold(
	struct vl53lb_hap_threshold *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_timing(
	struct vl53lb_hap_timing *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_ui(
	struct vl53lb_hap_ui_mode *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_pll_freq(
	struct vl53lb_hap_req_pll_freq *pstruct, const uint8_t *pbuff);

static inline uint32_t _decode_htol(
	struct vl53lb_hap_htol *pstruct, const uint8_t *pbuff);

static inline uint32_t _encode_mcu(
	const struct vl53lb_hap_mcu_debug *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_ana(
	const struct vl53lb_hap_ana_delays *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_rdout(
	const struct vl53lb_hap_rdout *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_phase_cfg(
	const struct vl53lb_hap_phase_cfg *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_vcsel_timing(
	const struct vl53lb_hap_vcsel_timing *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_cp_collapse(
	const struct vl53lb_hap_cp_collapse *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_sequencing_enables(
	const struct vl53lb_hap_sequencing_enables *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_hist_pipe_cfg(
	const struct vl53lb_hap_hist_pipe_cfg *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_hist_pipe_cal_xtalk_rate(
	const struct vl53lb_hap_hist_pipe_cal_xtalk_rate *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_hist_pipe_cal_xtalk_shape(
	const struct vl53lb_hap_hist_pipe_cal_xtalk_shape *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_sequencing_options(
	const struct vl53lb_hap_sequencing_options *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_vhv(
	const struct vl53lb_hap_vhv *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_ref_threshold(
	const struct vl53lb_hap_ref_threshold *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_dss(
	const struct vl53lb_hap_dss *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_phasecal(
	const struct vl53lb_hap_phasecal *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_notification(
	const struct vl53lb_hap_notification *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_threshold(
	const struct vl53lb_hap_threshold *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_timing(
	const struct vl53lb_hap_timing *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_ui(
	const struct vl53lb_hap_ui_mode *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_pll_freq(
	const struct vl53lb_hap_req_pll_freq *pstruct, uint8_t *pbuff);

static inline uint32_t _encode_htol(
	const struct vl53lb_hap_htol *pstruct, uint8_t *pbuff);

uint32_t vl53lb_decode_config(
	struct vl53lb_hap_device_cfg *pcfg, const struct vl53lb_cm_dev *palgo)
{
	uint32_t index = 0U;
	const uint8_t *pbuff = palgo->pbuffer;

	index += _decode_mcu(&pcfg->mcu, &pbuff[index]);

	index += _decode_ana(&pcfg->ana, &pbuff[index]);

	index += _decode_rdout(&pcfg->rdout, &pbuff[index]);

	index += _decode_phase_cfg(&pcfg->cfg, &pbuff[index]);

	index += _decode_vcsel_timing(&pcfg->vcsel_timing, &pbuff[index]);

	index += _decode_cp_collapse(&pcfg->cp_collapse, &pbuff[index]);

	index += _decode_sequencing_enables(
			&pcfg->sequencing_enables, &pbuff[index]);

	index += _decode_hist_pipe_cfg(&pcfg->hist_pipe_cfg, &pbuff[index]);

	index += _decode_hist_pipe_cal_xtalk_rate(
			&pcfg->xtalk_rate, &pbuff[index]);

	index += _decode_hist_pipe_cal_xtalk_shape(
			&pcfg->xtalk_shape, &pbuff[index]);

	index += _decode_sequencing_options(
			&pcfg->sequencing_options, &pbuff[index]);

	index += _decode_vhv(&pcfg->vhv, &pbuff[index]);

	index += _decode_ref_threshold(&pcfg->ref, &pbuff[index]);

	index += _decode_dss(&pcfg->dss, &pbuff[index]);

	index += _decode_phasecal(&pcfg->phasecal, &pbuff[index]);

	index += _decode_notification(&pcfg->notification, &pbuff[index]);

	index += _decode_threshold(&pcfg->threshold, &pbuff[index]);

	index += _decode_timing(&pcfg->timing, &pbuff[index]);

	index += _decode_ui(&pcfg->ui, &pbuff[index]);

	index += _decode_pll_freq(&pcfg->pll_freq, &pbuff[index]);

	index += _decode_htol(&pcfg->htol, &pbuff[index]);

	return index;
}

uint32_t vl53lb_encode_config(
	const struct vl53lb_hap_device_cfg *pcfg, struct vl53lb_cm_dev *palgo)
{
	uint32_t index = 0U;
	uint8_t *pbuff = palgo->pbuffer;

	index += _encode_mcu(&pcfg->mcu, &pbuff[index]);

	index += _encode_ana(&pcfg->ana, &pbuff[index]);

	index += _encode_rdout(&pcfg->rdout, &pbuff[index]);

	index += _encode_phase_cfg(&pcfg->cfg, &pbuff[index]);

	index += _encode_vcsel_timing(&pcfg->vcsel_timing, &pbuff[index]);

	index += _encode_cp_collapse(&pcfg->cp_collapse, &pbuff[index]);

	index += _encode_sequencing_enables(
			&pcfg->sequencing_enables, &pbuff[index]);

	index += _encode_hist_pipe_cfg(&pcfg->hist_pipe_cfg, &pbuff[index]);

	index += _encode_hist_pipe_cal_xtalk_rate(
			&pcfg->xtalk_rate, &pbuff[index]);

	index += _encode_hist_pipe_cal_xtalk_shape(
			&pcfg->xtalk_shape, &pbuff[index]);

	index += _encode_sequencing_options(
			&pcfg->sequencing_options, &pbuff[index]);

	index += _encode_vhv(&pcfg->vhv, &pbuff[index]);

	index += _encode_ref_threshold(&pcfg->ref, &pbuff[index]);

	index += _encode_dss(&pcfg->dss, &pbuff[index]);

	index += _encode_phasecal(&pcfg->phasecal, &pbuff[index]);

	index += _encode_notification(&pcfg->notification, &pbuff[index]);

	index += _encode_threshold(&pcfg->threshold, &pbuff[index]);

	index += _encode_timing(&pcfg->timing, &pbuff[index]);

	index += _encode_ui(&pcfg->ui, &pbuff[index]);

	index += _encode_pll_freq(&pcfg->pll_freq, &pbuff[index]);

	index += _encode_htol(&pcfg->htol, &pbuff[index]);

	return index;
}

uint32_t vl53lb_encode_xtalk(
	const struct vl53lb_hap_device_cfg *pcfg, struct vl53lb_cm_dev *palgo)
{
	uint32_t index = 0U;
	uint8_t *pbuff = palgo->pbuffer;

	index += _encode_hist_pipe_cal_xtalk_rate(
			&pcfg->xtalk_rate, &pbuff[index]);

	index += _encode_hist_pipe_cal_xtalk_shape(
			&pcfg->xtalk_shape, &pbuff[index]);

	return index;
}

uint32_t vl53lb_decode_xtalk(
	struct vl53lb_hap_device_cfg *pcfg, const struct vl53lb_cm_dev *palgo)
{
	const uint8_t *pbuff = palgo->pbuffer;
	uint32_t index = 0U;

	index += _decode_hist_pipe_cal_xtalk_rate(
			&pcfg->xtalk_rate, &pbuff[index]);

	index += _decode_hist_pipe_cal_xtalk_shape(
			&pcfg->xtalk_shape, &pbuff[index]);

	return index;
}

static inline uint32_t _decode_mcu(
	struct vl53lb_hap_mcu_debug *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->debug_modes.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->breakpoint_enables =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->logger_enable.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->debug =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->debug_manual_spads =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->fw_no_otp_cp =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->avg_temp_sel =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->full_crc_checksum_code =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_ana(
	struct vl53lb_hap_ana_delays *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->delays_avdd1v1_por =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->delays_pll_en =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->delays_pll_lock =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->delays_cp_en =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->delays_cp_rstn_overload =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->delays_continuity_ext =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->delays_wd_ext =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->vcsel_sel_ion =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_rdout(
	struct vl53lb_hap_rdout *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->enables.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->afe_en_rtn =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->afe_en_ref =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_phase_cfg(
	struct vl53lb_hap_phase_cfg *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->phase_rotation_increment_period =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_vcsel_timing(
	struct vl53lb_hap_vcsel_timing *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->tactive =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->tblank =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->tblank_offset =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->tdither_max =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->histo_bin_width =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->tamb_deadtime =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->ambient_window =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->ranging_window_multiple =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->hist_start_position =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->pulse_width =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_cp_collapse(
	struct vl53lb_hap_cp_collapse *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->retry =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->mode =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->force_min_spads.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_sequencing_enables(
	struct vl53lb_hap_sequencing_enables *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->enables.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_hist_pipe_cfg(
	struct vl53lb_hap_hist_pipe_cfg *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	pstruct->hist_mode.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->hist_start_bin_ref =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->hist_start_bin_rtn =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->hist_end_bin_ref =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->hist_end_bin_rtn =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_corr_temp_gain_factor =
		vl53lb_hap_decode_int16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->xtalk_corr_mode.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_adaptive_scaler =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->xtalk_margin_scaler =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->xtalk_adaptive_start_bin =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_adaptive_end_bin =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_adaptive_lower.bytes =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_adaptive_upper.bytes =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_adaptive_edge_offset =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_shape_widen_left =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->xtalk_shape_widen_right =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->corr_snr_wrap_safety_events =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->corr_snr_thresh =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->corr_edge_thresh_min_ambient =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->corr_edge_thresh_confidence =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->corr_closest_tgt_max_window =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->corr_closest_edge_max_window =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	for (i = 0; i < VL53LB_DEF__CORR_FILTER_COEFFS_SIZE; i++) {
		pstruct->corr_filter_coeffs_data[i] =
			vl53lb_hap_decode_uint16(&p_buff[buff_count]);
		buff_count += 2U;
	}

	pstruct->corr_filter_coeffs_size =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->pw_hist_search_start.bytes =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->pw_hist_search_end.bytes =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->pw_hist_window_start.bytes =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->pw_hist_window_end.bytes =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->pw_hist_filter_half_width =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->rate_pulse_width_corr =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->rate_temp_gain_corr_factor =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->rate_temp_corr_degc =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->rate_gain_corr_factor =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->rate_fractional_bits =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->rate_ctrl_temp_comp_en =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->range_gain_corr_factor =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->range_ctrl.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_hist_pipe_cal_xtalk_rate(
	struct vl53lb_hap_hist_pipe_cal_xtalk_rate *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->mcps_per_spad_max =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->mcps_per_spad_min =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->mcps_per_spad_default =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->mcps_frac_bits =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->silicon_temp_degc =
		vl53lb_hap_decode_int8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_hist_pipe_cal_xtalk_shape(
	struct vl53lb_hap_hist_pipe_cal_xtalk_shape *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	for (i = 0; i < VL53LB_DEF__SHAPE_LUT_SIZE; i++) {
		pstruct->lut_data[i] =
			vl53lb_hap_decode_uint8(&p_buff[buff_count]);
		buff_count += 1U;
	}

	for (i = 0; i < VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE; i++) {
		pstruct->leaky_init[i] =
			vl53lb_hap_decode_uint16(&p_buff[buff_count]);
		buff_count += 2U;
	}

	for (i = 0; i < VL53LB_DEF__SHAPE_LEAKY_COEFF_SIZE; i++) {
		pstruct->leaky_coeff[i] =
			vl53lb_hap_decode_uint8(&p_buff[buff_count]);
		buff_count += 1U;
	}

	pstruct->lut_size =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->lut_median_bin =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_sequencing_options(
	struct vl53lb_hap_sequencing_options *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->options =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_vhv(
	struct vl53lb_hap_vhv *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->temp_gradient =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->excess_bias =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_ref_threshold(
	struct vl53lb_hap_ref_threshold *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->low_rate_thresh_mcps =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->high_rate_thresh_mcps =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_dss(
	struct vl53lb_hap_dss *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	pstruct->dss_mode =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->tgt_rate_upper_thresh_mcps =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->tgt_rate_lower_thresh_mcps =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->init_spads_mpx =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->min_spads_mpx =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->max_spads_mpx =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->manual_mpx_en =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->min_disable =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->max_enable =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	for (i = 0; i < VL53LB_DEF__PROG_LUT_NON_APERTURE_SIZE; i++) {
		pstruct->prog_lut_non_aperture[i] =
			vl53lb_hap_decode_uint8(&p_buff[buff_count]);
		buff_count += 1U;
	}

	for (i = 0; i < VL53LB_DEF__PROG_LUT_APERTURE_SIZE; i++) {
		pstruct->prog_lut_aperture[i] =
			vl53lb_hap_decode_uint8(&p_buff[buff_count]);
		buff_count += 1U;
	}

	return buff_count;
}

static inline uint32_t _decode_phasecal(
	struct vl53lb_hap_phasecal *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->update_ctrl =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->tgt_phase =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	return buff_count;
}

static inline uint32_t _decode_notification(
	struct vl53lb_hap_notification *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->mode =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_threshold(
	struct vl53lb_hap_threshold *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->mode.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->distance_upper =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->distance_lower =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->pk_rate_upper =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->pk_rate_lower =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->snr_confidence_threshold =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	return buff_count;
}

static inline uint32_t _decode_timing(
	struct vl53lb_hap_timing *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->cal_select =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->req_spread_spectrum_pc =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->req_frame_rate =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	pstruct->req_tint =
		vl53lb_hap_decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	return buff_count;
}

static inline uint32_t _decode_ui(
	struct vl53lb_hap_ui_mode *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->range_mode =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->report_mode =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->result_packet_enables.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	pstruct->sram_raw_hist_copy_en.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _decode_pll_freq(
	struct vl53lb_hap_req_pll_freq *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->req_pll_freq_mhz =
		vl53lb_hap_decode_uint16(&p_buff[buff_count]);
	buff_count += 2U;

	return buff_count;
}

static inline uint32_t _decode_htol(
	struct vl53lb_hap_htol *pstruct, const uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	const uint8_t *p_buff = pbuff;

	pstruct->htol_config.bytes =
		vl53lb_hap_decode_uint8(&p_buff[buff_count]);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_mcu(
	const struct vl53lb_hap_mcu_debug *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->debug_modes.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->breakpoint_enables);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->logger_enable.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->debug);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->debug_manual_spads);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->fw_no_otp_cp);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->avg_temp_sel);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->full_crc_checksum_code);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_ana(
	const struct vl53lb_hap_ana_delays *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_avdd1v1_por);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_pll_en);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_pll_lock);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_cp_en);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_cp_rstn_overload);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_continuity_ext);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->delays_wd_ext);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->vcsel_sel_ion);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_rdout(
	const struct vl53lb_hap_rdout *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->enables.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->afe_en_rtn);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->afe_en_ref);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_phase_cfg(
	const struct vl53lb_hap_phase_cfg *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->phase_rotation_increment_period);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_vcsel_timing(
	const struct vl53lb_hap_vcsel_timing *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->tactive);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->tblank);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->tblank_offset);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->tdither_max);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->histo_bin_width);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->tamb_deadtime);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->ambient_window);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->ranging_window_multiple);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->hist_start_position);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->pulse_width);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_cp_collapse(
	const struct vl53lb_hap_cp_collapse *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->retry);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->mode);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->force_min_spads.bytes);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_sequencing_enables(
	const struct vl53lb_hap_sequencing_enables *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->enables.bytes);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_hist_pipe_cfg(
	const struct vl53lb_hap_hist_pipe_cfg *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->hist_mode.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->hist_start_bin_ref);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->hist_start_bin_rtn);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->hist_end_bin_ref);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->hist_end_bin_rtn);
	buff_count += 1U;

	vl53lb_hap_encode_int16(
		&p_buff[buff_count], pstruct->xtalk_corr_temp_gain_factor);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->xtalk_corr_mode.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->xtalk_adaptive_scaler);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->xtalk_margin_scaler);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->xtalk_adaptive_start_bin);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->xtalk_adaptive_end_bin);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->xtalk_adaptive_lower.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->xtalk_adaptive_upper.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->xtalk_adaptive_edge_offset);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->xtalk_shape_widen_left);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->xtalk_shape_widen_right);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->corr_snr_wrap_safety_events);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->corr_snr_thresh);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->corr_edge_thresh_min_ambient);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->corr_edge_thresh_confidence);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->corr_closest_tgt_max_window);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->corr_closest_edge_max_window);
	buff_count += 1U;

	for (i = 0U; i < VL53LB_DEF__CORR_FILTER_COEFFS_SIZE; i++) {
		vl53lb_hap_encode_uint16(
			&p_buff[buff_count], pstruct->corr_filter_coeffs_data[i]);
		buff_count += 2U;
	}

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->corr_filter_coeffs_size);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->pw_hist_search_start.offset);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->pw_hist_search_end.offset);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->pw_hist_window_start.offset);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->pw_hist_window_end.offset);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->pw_hist_filter_half_width);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->rate_pulse_width_corr);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->rate_temp_gain_corr_factor);
	buff_count += 2U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->rate_temp_corr_degc);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->rate_gain_corr_factor);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->rate_fractional_bits);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->rate_ctrl_temp_comp_en);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->range_gain_corr_factor);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->range_ctrl.bytes);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_hist_pipe_cal_xtalk_rate(
	const struct vl53lb_hap_hist_pipe_cal_xtalk_rate *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->mcps_per_spad_max);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->mcps_per_spad_min);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->mcps_per_spad_default);
	buff_count += 4U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->mcps_frac_bits);
	buff_count += 1U;

	vl53lb_hap_encode_int8(
		&p_buff[buff_count], pstruct->silicon_temp_degc);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_hist_pipe_cal_xtalk_shape(
	const struct vl53lb_hap_hist_pipe_cal_xtalk_shape *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	for (i = 0U; i < VL53LB_DEF__SHAPE_LUT_SIZE; i++) {
		vl53lb_hap_encode_uint8(
			&p_buff[buff_count], pstruct->lut_data[i]);
		buff_count += 1U;
	}

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_INIT_SIZE; i++) {
		vl53lb_hap_encode_uint16(
			&p_buff[buff_count], pstruct->leaky_init[i]);
		buff_count += 2U;
	}

	for (i = 0U; i < VL53LB_DEF__SHAPE_LEAKY_COEFF_SIZE; i++) {
		vl53lb_hap_encode_uint8(
			&p_buff[buff_count], pstruct->leaky_coeff[i]);
		buff_count += 1U;
	}

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->lut_size);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->lut_median_bin);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_sequencing_options(
	const struct vl53lb_hap_sequencing_options *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->options);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_vhv(
	const struct vl53lb_hap_vhv *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->temp_gradient);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->excess_bias);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_ref_threshold(
	const struct vl53lb_hap_ref_threshold *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->low_rate_thresh_mcps);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->high_rate_thresh_mcps);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_dss(
	const struct vl53lb_hap_dss *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->dss_mode);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->tgt_rate_upper_thresh_mcps);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->tgt_rate_lower_thresh_mcps);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->init_spads_mpx);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->min_spads_mpx);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->max_spads_mpx);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->manual_mpx_en);
	buff_count += 2U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->min_disable);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->max_enable);
	buff_count += 1U;

	for (i = 0U; i < VL53LB_DEF__PROG_LUT_NON_APERTURE_SIZE; i++) {
		vl53lb_hap_encode_uint8(
			&p_buff[buff_count], pstruct->prog_lut_non_aperture[i]);
		buff_count += 1U;
	}

	for (i = 0U; i < VL53LB_DEF__PROG_LUT_APERTURE_SIZE; i++) {
		vl53lb_hap_encode_uint8(
			&p_buff[buff_count], pstruct->prog_lut_aperture[i]);
		buff_count += 1U;
	}

	return buff_count;
}

static inline uint32_t _encode_phasecal(
	const struct vl53lb_hap_phasecal *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->update_ctrl);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->tgt_phase);
	buff_count += 2U;

	return buff_count;
}

static inline uint32_t _encode_notification(
	const struct vl53lb_hap_notification *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->mode);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_threshold(
	const struct vl53lb_hap_threshold *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->mode.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->distance_upper);
	buff_count += 2U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->distance_lower);
	buff_count += 2U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->pk_rate_upper);
	buff_count += 4U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->pk_rate_lower);
	buff_count += 4U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->snr_confidence_threshold);
	buff_count += 2U;

	return buff_count;
}

static inline uint32_t _encode_timing(
	const struct vl53lb_hap_timing *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->cal_select);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->req_spread_spectrum_pc);
	buff_count += 1U;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->req_frame_rate);
	buff_count += 2U;

	vl53lb_hap_encode_uint32(
		&p_buff[buff_count], pstruct->req_tint);
	buff_count += 4U;

	return buff_count;
}

static inline uint32_t _encode_ui(
	const struct vl53lb_hap_ui_mode *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->range_mode);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->report_mode);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->result_packet_enables.bytes);
	buff_count += 1U;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->sram_raw_hist_copy_en.bytes);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t _encode_pll_freq(
	const struct vl53lb_hap_req_pll_freq *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint16(
		&p_buff[buff_count], pstruct->req_pll_freq_mhz);
	buff_count += 2U;

	return buff_count;
}

static inline uint32_t _encode_htol(
	const struct vl53lb_hap_htol *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	vl53lb_hap_encode_uint8(
		&p_buff[buff_count], pstruct->htol_config.bytes);
	buff_count += 1U;

	return buff_count;
}
