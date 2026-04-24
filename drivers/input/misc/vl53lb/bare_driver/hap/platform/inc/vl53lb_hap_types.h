/*******************************************************************************
* @file    vl53lb_hap_types.h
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

#ifndef __VL53LB_HAP_TYPES_H__
#define __VL53LB_HAP_TYPES_H__

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/stddef.h>
#include <linux/kernel.h>
#include <linux/string.h>
#else
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#endif

#ifndef NULL
#error "Error NULL definition should be done. Please add required include "
#endif

#if defined(__BORLANDC__)
#include <vector>
#endif

#if !defined(_MSC_VER) && !defined(__BORLANDC__) && !defined(__KERNEL__)
#include <stdbool.h>
#else
#pragma once

#define false   0
#define true    1

#define bool int
#endif

#if !defined(STDINT_H) && !defined(_STDINT_H) && !defined(__STDINT_H) && !defined(_GCC_STDINT_H) && !defined(__STDINT_DECLS) && !defined(_GCC_WRAP_STDINT_H)  && !defined(_STDINT) && !defined(__KERNEL__)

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

#endif /* __VL53LB_TYPES_H__ */
