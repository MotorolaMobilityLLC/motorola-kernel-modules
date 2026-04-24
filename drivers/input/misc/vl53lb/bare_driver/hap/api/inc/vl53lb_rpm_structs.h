/*******************************************************************************
* @file    vl53lb_rpm_structs.h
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

#ifndef __VL53LB_RPM_STRUCTS_H__
#define __VL53LB_RPM_STRUCTS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"
#include "vl53lb_hap_common_unions.h"

struct vl53lb_rpm_dev {

	uint8_t *pbuffer;

	uint32_t buffer_size;

	union vl53lb_hap_result_packet_enables_u result_packet_enables;

	union vl53lb_hap_sram_raw_u sram_raw_hist_copy_en;
};

#ifdef __cplusplus
}
#endif

#endif
