/**
 ******************************************************************************
 * @file    platform_log.h
 * @author  IMG SW Application Team
 * @brief   This file contains all the platform log functions prototypes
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

#ifndef _PLATFORM_LOG_H_
#define _PLATFORM_LOG_H_

/* Cauton log uses UART on H533, not possible along TinyRPC ! */
#define VL53LB_LOG_ENABLE

#ifdef __cplusplus
extern "C" {
#endif

#ifdef VL53LB_LOG_ENABLE

#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/stdarg.h>
#include <linux/types.h>

#define VL53LB_LOG_PREFIX "vl53lb/core : "

static inline void VL53LB_trace_print_module_function(const char *fmt, ...)
{
    va_list args;
    struct va_format vaf;

    va_start(args, fmt);
    vaf.fmt = fmt;
    vaf.va = &args;
    pr_info(VL53LB_LOG_PREFIX "%pV", &vaf);
    va_end(args);
}

#define _LOG_TRACE_PRINT(fmt, ...) \
    VL53LB_trace_print_module_function(fmt, ##__VA_ARGS__)

#define _LOG_FUNCTION_START(fmt, ...) \
    VL53LB_trace_print_module_function("<START> %s " fmt "\n", \
                                       __func__, ##__VA_ARGS__)

#define _LOG_FUNCTION_END(status, ...) \
    VL53LB_trace_print_module_function("<END> %s status %d\n", \
                                       __func__, (int)(status), ##__VA_ARGS__)

#else

#define _LOG_TRACE_PRINT(function, ...)
#ifdef STACK_USAGE_DISPLAY
void UpdateStackBot(const char *func_name);
#define _LOG_FUNCTION_START(fmt, ...) UpdateStackBot(__FUNCTION__)
#else
#define _LOG_FUNCTION_START(fmt, ...)
#endif
#define _LOG_FUNCTION_END(status, ...)

#endif

#ifdef __cplusplus
}
#endif

#endif /* _PLATFORM_LOG_H_ */
