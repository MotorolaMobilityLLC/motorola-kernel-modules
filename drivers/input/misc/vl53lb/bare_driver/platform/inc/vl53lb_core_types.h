/**
 ******************************************************************************
 * @file    vl53lb_core_types.h
 * @author  IMG SW Application Team
 * @brief   This file contains all the platform functions prototypes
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

#ifndef _VL53LB_CORE_TYPES_
#define _VL53LB_CORE_TYPES_

#ifdef __cplusplus
extern "C" {
#endif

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

#if !defined(STDINT_H) && !defined(_STDINT_H) && !defined(__STDINT_H) && !defined(_GCC_STDINT_H) && \
    !defined(__STDINT_DECLS) && !defined(_GCC_WRAP_STDINT_H) && !defined(_STDINT) && !defined(__KERNEL__)

#pragma message("Please review  type definition of STDINT define for your platform and add to list above ")

typedef unsigned long long uint64_t;

typedef unsigned int uint32_t;

typedef int int32_t;

typedef unsigned short uint16_t;

typedef short int16_t;

typedef unsigned char uint8_t;

typedef signed char int8_t;

#endif

#ifdef __cplusplus
}
#endif

#endif /* _VL53LB_CORE_TYPES_ */
