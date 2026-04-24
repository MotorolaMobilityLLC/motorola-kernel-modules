/*******************************************************************************
* @file    vl53lb_maths_macros.h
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
#ifndef __VL53LB_MATHS_MACROS_H__
#define __VL53LB_MATHS_MACROS_H__

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __KERNEL__
#include <linux/math64.h>
#include <linux/kernel.h>
#else
#include "vl53lb_maths_int_sqrt.h"
#include <math.h>
#endif
#include "vl53lb_hap_types.h"

/**
 * @defgroup vl53lb_maths_macros VL53LB Maths Layer Macros
 * @brief Platform algo macro definitions for math functions
 * @{
 */

/**
 * @def VL53LB_DIV_32D32_32
 * @brief customer supplied division operation - 64-bit unsigned
 *
 * @param[in] dividend      unsigned 64-bit numerator
 * @param[in] divisor       unsigned 64-bit denominator
 *
 * @return     res : 32-bit result
 */
#ifdef __KERNEL__
#define VL53LB_DIV_32D32_32(dividend, divisor) \
	((uint32_t)(div64_u64((dividend), (divisor))))
#else
#define VL53LB_DIV_32D32_32(dividend, divisor) ((dividend) / (divisor))
#endif


/**
 * @def VL53LB_DIVS_32D32_32
 * @brief customer supplied division operation - 64-bit signed
 *
 * @param[in] dividend      signed 64-bit numerator
 * @param[in] divisor       signed 64-bit denominator
 *
 * @return     res : 64-bit result
 */
#ifdef __KERNEL__
#define VL53LB_DIVS_32D32_32(dividend, divisor) \
	((int32_t)(div64_s64((dividend), (divisor))))
#else
#define VL53LB_DIVS_32D32_32(dividend, divisor) ((dividend) / (divisor))
#endif

/**
 * @def VL53LB_MUL_32X32_32
 * @brief Calculates the 64-bit result for the multiplication of two 32-bit
 *        unsigned numbers
 *
 * @param[in]  a0 : input unsigned 32-bit integer
 * @param[in]  a1 : input unsigned 32-bit integer
 * @param[in]  ds : downshift after multiplication
 *
 * @return     res : unsigned 32-bit result
 */

#define VL53LB_MUL_32X32_32(a0, a1, ds) \
	 ((uint32_t)((((uint64_t)(a0)) * ((uint64_t)(a1))) >> (ds)))

/**
 * @def VL53LB_MULS_32X32_32
 * @brief Calculates the 64-bit result for the multiplication of two 32-bit
 *        signed numbers
 *
 * @param[in]  a0 : input signed 32-bit integer
 * @param[in]  a1 : input signed 32-bit integer
 * @param[in]  ds : downshift after multiplication
 *
 * @return     res : signed 32-bit result
 */
#define VL53LB_MULS_32X32_32(a0, a1, ds)  \
	((int32_t)((((int64_t)(a0)) * ((int64_t)(a1))) >> (ds)))


/**
 * @def VL53LB_DIV_64D64_64
 * @brief customer supplied division operation - 64-bit unsigned
 *
 * @param[in] dividend      unsigned 64-bit numerator.
 * @param[in] divisor       unsigned 64-bit denominator.
 *
 * @return     res : 64-bit result.
 */
#ifdef __KERNEL__
#define VL53LB_DIV_64D64_64(dividend, divisor) \
	(div64_u64((dividend), (divisor)))
#else
#define VL53LB_DIV_64D64_64(dividend, divisor) ((dividend) / (divisor))
#endif

/**
 * @def VL53LB_DIVS_64D64_64
 * @brief customer supplied division operation - 64-bit signed
 *
 * @param[in] dividend      signed 64-bit numerator.
 * @param[in] divisor       signed 64-bit denominator.
 *
 * @return     res : 64-bit result.
 */
#ifdef __KERNEL__
#define VL53LB_DIVS_64D64_64(dividend, divisor) \
	(div64_s64((dividend), (divisor)))
#else
#define VL53LB_DIVS_64D64_64(dividend, divisor) ((dividend) / (divisor))
#endif

/**
 * @def VL53LB_MUL_32X32_64
 * @brief Calculates the 64-bit result for the multiplication of two 32-bit
 *        unsigned numbers
 *
 * @param[in] a0 : input unsigned 32-bit integer
 * @param[in] a1 : input unsigned 32-bit integer
 *
 * @return     res : unsigned 64-bit result
 */
#ifdef __KERNEL__
#define VL53LB_MUL_32X32_64(a0, a1) (mul_u32_u32((a0), (a1)))
#else
#define VL53LB_MUL_32X32_64(a0, a1) \
	((uint64_t)((uint64_t)(a0) * (uint64_t)(a1)))
#endif

/**
 * @def VL53LB_MULS_32X32_64
 * @brief Calculates the 64-bit result for the multiplication of two 32-bit
 *        signed numbers
 *
 * @param[in]  a0 : input signed 32-bit integer
 * @param[in]  a1 : input signed 32-bit integer
 *
 * @return     res : signed 64-bit result
 */

#define VL53LB_MULS_32X32_64(a0, a1) ((int64_t)((int64_t)(a0) * (int64_t)(a1)))


/**
 * @def VL53LB_INTEGER_SQRT
 * @brief Calculates the square root of the input 32-b integer
 * *
 * @param[in]  num : input unsigned 32-bit integer
 *
 * @return     res : square root result - unsigned 32-bit integer
 */
#ifdef __KERNEL__
#define VL53LB_INTEGER_SQRT(num) (int_sqrt((num)))
#else
#define VL53LB_INTEGER_SQRT(num) (vl53lb_integer_sqrt((num)))
#endif


/**
 * @def VL53LB_INTEGER_SQRT_64
 * @brief Calculates the square root of the input 64-b integer
 * *
 * @param[in]  num : input unsigned 64-bit integer
 *
 * @return     res : square root result - unsigned 64-bit integer
 */
#ifdef __KERNEL__
#define VL53LB_INTEGER_SQRT_64(num) int_sqrt64((u64)(num))
#else
#define VL53LB_INTEGER_SQRT_64(num) vl53lb_integer_sqrt_64(num)
#endif

/**
 * @brief Returns the number of leading zero bits in the input unsigned 32-bit integer,
 *        starting from bit 31 down to bit 0
 *
 * @param[in]  num : input unsigned 32-bit integer
 *
 * @return     res : number of leading zero bits - signed 32-bit integer
 */

#ifdef _WINDOWS
#define VL53LB_LEADING_ZERO_COUNT(num) (_lzcnt_u32((num)))
#else
#define VL53LB_LEADING_ZERO_COUNT(num) (__builtin_clz((num)))
#endif

/**
 * @brief Returns the absolute value of an integer.
 *
 * @param[in]  num : input signed 32-bit integer
 *
 * @return     res : signed 32-bit result
 */
#define VL53LB_ABS_VALUE(num) (abs((num)))

#ifdef __cplusplus
}
#endif

/**
 * @}
 */

#endif /* VL53LB_MATHS_MACROS_H */
