/*******************************************************************************
* @file    vl53lb_range_packet_mapper.h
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

#ifndef __VL53LB_RANGE_PACKET_MAPPER_H__
#define __VL53LB_RANGE_PACKET_MAPPER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_common_maps.h"
#include "vl53lb_rpm_structs.h"

#define VL53LB_ASSIGN_RPM_STRUCT(palgo, buff_ptr, buff_size) \
do {\
	(palgo)->pbuffer = buff_ptr;\
	(palgo)->buffer_size = buff_size;\
	(palgo)->result_packet_enables.bytes = 0;\
	(palgo)->sram_raw_hist_copy_en.bytes = 0;\
} while (0)

#define VL53LB_ASSIGN_RPM_STRUCT_NULL(palgo) \
do {\
	(palgo)->pbuffer = NULL;\
	(palgo)->buffer_size = 0;\
	(palgo)->result_packet_enables.bytes = 0;\
	(palgo)->sram_raw_hist_copy_en.bytes = 0;\
} while (0)

int32_t vl53lb_range_packet_mapper_version(struct vl53lb_version *pversion);

int32_t vl53lb_range_packet_mapper_set_defaults(
	struct vl53lb_hap_algo_input *pdevice);

int32_t vl53lb_range_packet_mapper(
	struct vl53lb_hap_algo_input *pdevice, struct vl53lb_rpm_dev *palgo);

#ifdef __cplusplus
}
#endif

#endif
