/*******************************************************************************
* @file    vl53lb_cm_structs.h
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
*******************************************************************************/

#ifndef __VL53LB_CM_STRUCTS_H__
#define __VL53LB_CM_STRUCTS_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include "vl53lb_hap_types.h"

struct vl53lb_cm_dev {
	uint8_t *pbuffer;
	uint32_t buffer_size;
};

#ifdef __cplusplus
}
#endif

#endif
