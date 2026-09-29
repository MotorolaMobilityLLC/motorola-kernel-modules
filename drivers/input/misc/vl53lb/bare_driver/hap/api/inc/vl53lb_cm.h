/*******************************************************************************
* @file    vl53lb_cm.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef VL53LB_CM_H_
#define VL53LB_CM_H_

#include "vl53lb_cm_structs.h"
#include "vl53lb_hap_common_maps.h"

#ifdef __cplusplus
extern "C"
{
#endif

uint32_t vl53lb_decode_config(
	struct vl53lb_hap_device_cfg *pcfg, const struct vl53lb_cm_dev *palgo);

uint32_t vl53lb_encode_config(
	const struct vl53lb_hap_device_cfg *pcfg, struct vl53lb_cm_dev *palgo);

uint32_t vl53lb_encode_xtalk(
	const struct vl53lb_hap_device_cfg *pcfg, struct vl53lb_cm_dev *palgo);

uint32_t vl53lb_decode_xtalk(
	struct vl53lb_hap_device_cfg *pcfg, const struct vl53lb_cm_dev *palgo);

#ifdef __cplusplus
}
#endif

#endif
