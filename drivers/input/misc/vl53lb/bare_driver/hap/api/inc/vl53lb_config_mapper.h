/*******************************************************************************
* @file    vl53lb_config_mapper.h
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

#ifndef __VL53LB_CONFIG_MAPPER_H__
#define __VL53LB_CONFIG_MAPPER_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include "vl53lb_hap_common_maps.h"
#include "vl53lb_cm_structs.h"

#define VL53LB_EXPECTED_CONFIG_BUFFER_SIZE ((uint32_t) 193U)

#define VL53LB_EXPECTED_XTALK_BUFFER_SIZE ((uint32_t) 30U)

#define VL53LB_ASSIGN_CM_STRUCT(palgo, buff_ptr, buff_size) \
do {\
	(palgo)->pbuffer = buff_ptr;\
	(palgo)->buffer_size = buff_size;\
} while (0)

#define VL53LB_ASSIGN_CM_STRUCT_NULL(palgo) \
do {\
	(palgo)->pbuffer = NULL;\
	(palgo)->buffer_size = 0U;\
} while (0)

int32_t vl53lb_config_mapper_version(struct vl53lb_version *pversion);

int32_t vl53lb_config_mapper(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo);

int32_t vl53lb_config_mapper_encode(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo);

int32_t vl53lb_config_mapper_xtalk_encode(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo);

int32_t vl53lb_config_mapper_xtalk_decode(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_cm_dev *palgo);

#ifdef __cplusplus
}
#endif

#endif
