/*******************************************************************************
* @file    vl53lb_nvm_mapper_structs.h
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

#ifndef __VL53LB_NVM_MAPPER_STRUCTS_H__
#define __VL53LB_NVM_MAPPER_STRUCTS_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include "vl53lb_hap_types.h"

struct vl53lb_nvm_cal_dev {
	uint8_t *pbuffer;
	uint32_t buffer_size;
};

#ifdef __cplusplus
}
#endif

#endif
