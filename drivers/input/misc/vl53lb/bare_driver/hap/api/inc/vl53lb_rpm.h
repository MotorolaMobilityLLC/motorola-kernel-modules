/*******************************************************************************
* @file    vl53lb_rpm.h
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

#ifndef __VL53LB_RPM_H__
#define __VL53LB_RPM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_common_maps.h"
#include "vl53lb_rpm_structs.h"

uint32_t vl53lb_decode_range_packet(
		struct vl53lb_hap_device_results *presults,
		struct vl53lb_rpm_dev *palgo);

#ifdef __cplusplus
}
#endif

#endif
