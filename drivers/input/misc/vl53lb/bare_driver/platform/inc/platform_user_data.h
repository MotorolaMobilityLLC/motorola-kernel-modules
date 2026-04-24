/**
 ******************************************************************************
 * @file    platform_user_data.h
 * @author  IMG SW Application Team
 * @brief   This file contains user customizable structures
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#ifndef _PLATFORM_USER_DATA_H_
#define _PLATFORM_USER_DATA_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "platform_log.h"
#include "vl53lb_def.h"
#ifdef __KERNEL__
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/types.h>
#else
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#endif

/** @defgroup VL53LB_Platform_user_group VL53LB User platform abstraction layer
 *  @brief VL53LB User platform abstraction layer
 *  @{
 */

/**
 * @brief user's platform customized IO access structure
 */
typedef struct {
    void *bus;
    uint8_t address;
    void *htim;
} io_vl53lb_t; /* redefine here your bus setting data structure (i2c/i3c, address, misc pointer, etc) */

/**
 * @brief user's platform customized configuration structure
 */
typedef struct {
    vl53lb_devdata_t data; /* this field must be kept as it is */
    io_vl53lb_t iodata;    /* bus setting data (i2c/i3c, address, etc) */
} vl53lb_configuration_t;

/** @} VL53LB_Platform_user_group */

#ifdef __cplusplus
}
#endif

#endif /* _PLATFORM_USER_DATA_H_ */
