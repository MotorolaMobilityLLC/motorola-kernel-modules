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
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
*
*******************************************************************************/

#ifndef __VL53LB_CM_H__
#define __VL53LB_CM_H__

#include "vl53lb_cm_structs.h"
#include "vl53lb_hap_common_maps.h"

#ifdef __cplusplus
extern "C"
{
#endif

uint32_t vl53lb_decode_config(
	struct vl53lb_hap_device_cfg *pcfg, const struct vl53lb_cm_dev *palgo);

uint32_t vl53lb_encode_config(
	struct vl53lb_hap_device_cfg *pcfg, struct vl53lb_cm_dev *palgo);

uint32_t vl53lb_encode_xtalk(
	struct vl53lb_hap_device_cfg *pcfg, struct vl53lb_cm_dev *palgo);

uint32_t vl53lb_decode_xtalk(
	struct vl53lb_hap_device_cfg *pcfg, const struct vl53lb_cm_dev *palgo);

#ifdef __cplusplus
}
#endif

#endif
