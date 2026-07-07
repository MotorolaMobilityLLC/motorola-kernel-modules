/*******************************************************************************
* @file    vl53lb_hist_pipe_gen2.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef _VL53LB_HIST_PIPE_GEN2_H_
#define _VL53LB_HIST_PIPE_GEN2_H_

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_structs.h"
#include "vl53lb_hap_common_maps.h"
#include "vl53lb_hip2_maps.h"
#include "vl53lb_xc1_maps.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t vl53lb_hist_pipe_gen2_get_version(
	struct vl53lb_hip2_version   *pversion);

int32_t vl53lb_hist_pipe_gen2_set_config(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal);

int32_t vl53lb_hist_pipe_gen2_set_defaults(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal);

int32_t vl53lb_hist_pipe_gen2_adaptive_init_buffer(
	struct  vl53lb_hap_algo_input  *pdevice,
	uint8_t                        *pbuff,
	uint32_t                        buff_size);

int32_t vl53lb_hist_pipe_gen2_adaptive_encode_buffer(
	struct  vl53lb_hap_algo_input  *pdevice,
	uint8_t                        *pbuff,
	uint32_t                        buff_size);

int32_t vl53lb_hist_pipe_gen2_adaptive_decode_buffer(
	uint8_t                        *pbuff,
	uint32_t                        buff_size,
	struct  vl53lb_hap_algo_input  *pdevice);

int32_t vl53lb_hist_pipe_gen2_main(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_hip2_work       *pwork,
	struct  vl53lb_xc1_algo        *pcal);

int32_t vl53lb_hist_pipe_gen2_fini(
	struct  vl53lb_hap_algo_input  *pdevice,
	struct  vl53lb_hip2_algo       *palgo,
	struct  vl53lb_xc1_algo        *pcal);

#ifdef __cplusplus
}
#endif

#endif
