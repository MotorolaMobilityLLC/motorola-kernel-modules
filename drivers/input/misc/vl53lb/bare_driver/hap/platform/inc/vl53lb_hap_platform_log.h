/*******************************************************************************
* @file    vl53lb_hap_platform_log.h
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
#ifndef __VL53LB_HAP_PLATFORM_LOG_H__
#define __VL53LB_HAP_PLATFORM_LOG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_hap_types.h"

#ifdef VL53LB_HAP_LOG_ENABLE
#include <linux/kernel.h>
/**
 * Logging info level macro, it is expected that the customer will update this macro
 * to use the platform specific logging function.
 * For example, this could be a printf, or a logging function that writes to a file
 * or a logging function that sends the log to a remote server.  Or for example android log.
 * VL53LB_HAP_LOGI(fmt, ...) __android_log_print(ANDROID_LOG_INFO, LOG_MTP, __VA_ARGS__)
 */
#define VL53LB_HAP_LOGI(fmt, ...) pr_info("vl53lb/hap: %s: " fmt, __func__, ##__VA_ARGS__)
/**
 * Logging debug level macro, it is expected that the customer will update this macro
 * to use the platform specific logging function.
 * For example, this could be a printf, or a logging function that writes to a file
 * or a logging function that sends the log to a remote server.
 */
#define VL53LB_HAP_LOGD(fmt, ...) pr_debug("vl53lb/hap: %s: " fmt, __func__, ##__VA_ARGS__)
/**
 * Logging error level macro, it is expected that the customer will update this macro
 * to use the platform specific logging function.
 * For example, this could be a printf, or a logging function that writes to a file
 * or a logging function that sends the log to a remote server.
 */
#define VL53LB_HAP_LOGE(fmt, ...) pr_err("vl53lb/hap: %s: " fmt, __func__, ##__VA_ARGS__)
/**
 * Logging warning level macro, it is expected that the customer will update this macro
 * to use the platform specific logging function.
 * For example, this could be a printf, or a logging function that writes to a file
 * or a logging function that sends the log to a remote server.
 */
#define VL53LB_HAP_LOGW(fmt, ...) pr_info("vl53lb/hap: %s: " fmt, __func__, ##__VA_ARGS__)

#else

/**
 * Logging info level macro
 */
#define VL53LB_HAP_LOGI(...) ((void)0)
/**
 * Logging debug level macro
 */
#define VL53LB_HAP_LOGD(...) ((void)0)
/**
 * Logging error level macro
 */
#define VL53LB_HAP_LOGE(...) ((void)0)
/**
 * Logging warning level macro
 */
#define VL53LB_HAP_LOGW(...) ((void)0)

#endif

#ifdef __cplusplus
}
#endif

#endif  /* _PLATFORM_LOG_H_ */
