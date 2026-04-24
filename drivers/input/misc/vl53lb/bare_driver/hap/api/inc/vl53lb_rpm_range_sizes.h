/*******************************************************************************
* @file    vl53lb_rpm_range_sizes.h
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

#ifndef __VL53LB_RPM_RANGE_SIZES_H__
#define __VL53LB_RPM_RANGE_SIZES_H__

#include "vl53lb_hap_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_RPM_RESULTS_SPARE_SZ \
	((uint32_t) 0)
#define VL53LB_RPM_REF_HIST_INT_SZ \
	((uint32_t) 0)
#define VL53LB_RPM_RTN_HIST_INT_SZ \
	((uint32_t) 0)

#define VL53LB_RPM_HIST_INT_CRC_SZ \
	((uint32_t) 1)

#define VL53LB_RPM_REF_HIST_EVENTS_SZ \
	((uint32_t) 100)

#define VL53LB_RPM_RTN_HIST_EVENTS_SZ \
	((uint32_t) 388)

#define VL53LB_RPM_HIST_CRC_SZ \
	((uint32_t) 1)

#define VL53LB_RPM_HIST_META_DATA_SZ \
	((uint32_t) 23)

#define VL53LB_RPM_RNG_META_DATA_SZ \
	((uint32_t) 17)

#define VL53LB_RPM_RTN_HIST_RANGE_DATA_SZ \
	((uint32_t) 21)

#define VL53LB_RPM_REF_HIST_RANGE_DATA_SZ \
	((uint32_t) 15)

#define VL53LB_RPM_PHASE_DATA_SZ \
	((uint32_t) 17)

#define VL53LB_RPM_INTENSITY_MAP_SZ \
	((uint32_t) 0)

#define VL53LB_RPM_TOTAL_DATA_SIZE \
	(VL53LB_RPM_RESULTS_SPARE_SZ + \
	 VL53LB_RPM_REF_HIST_EVENTS_SZ + \
	 VL53LB_RPM_RTN_HIST_EVENTS_SZ + \
	 VL53LB_RPM_REF_HIST_INT_SZ + \
	 VL53LB_RPM_RTN_HIST_INT_SZ + \
	 VL53LB_RPM_HIST_INT_CRC_SZ + \
	 VL53LB_RPM_HIST_INT_CRC_SZ + \
	 VL53LB_RPM_HIST_CRC_SZ + \
	 VL53LB_RPM_HIST_CRC_SZ + \
	 VL53LB_RPM_PHASE_DATA_SZ + \
	 VL53LB_RPM_INTENSITY_MAP_SZ + \
	 VL53LB_RPM_REF_HIST_RANGE_DATA_SZ + \
	 VL53LB_RPM_HIST_META_DATA_SZ + \
	 VL53LB_RPM_RNG_META_DATA_SZ + \
	 VL53LB_RPM_RTN_HIST_RANGE_DATA_SZ)

#ifdef __cplusplus
}
#endif

#endif
