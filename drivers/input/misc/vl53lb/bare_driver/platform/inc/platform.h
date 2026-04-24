/**
 ******************************************************************************
 * @file    platform.h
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

#ifndef _PLATFORM_H_
#define _PLATFORM_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb_core_types.h"

#include "platform_log.h"
#include "platform_user_data.h"

/** @defgroup VL53LB_Platform_group VL53LB User platform abstraction layer
 *  @brief VL53LB User platform abstraction layer
 *  @{
 */

typedef uint8_t vl53lb_error_t;

/**
 * @brief Mandatory function used to read buffer of bytes.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to read.
 * @param p_value : Pointer of bytes buffer to read.
 * @param size : size of the buffer to read.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_read(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t *p_value, uint32_t size);

/**
 * @brief Mandatory function used to write buffer of bytes.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to write.
 * @param p_value : Pointer of bytes buffer to write.
 * @param size : size of the buffer to write.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_write(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t *p_value, uint32_t size);

/**
 * @brief Mandatory function used to read one single byte.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to read.
 * @param p_value : Pointer of value to read.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_read8(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t *p_value);

/**
 * @brief Mandatory function used to write one single byte.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to write.
 * @param value : value to write.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_write8(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t value);

/**
 * @brief Mandatory function used to read word.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to read.
 * @param p_value : Pointer of value to read.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_read16(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint16_t *p_value);

/**
 * @brief Mandatory function used to write word.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to write.
 * @param value : value to write.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_write16(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint16_t value);

/**
 * @brief Mandatory function used to read double word.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to read.
 * @param p_value : Pointer of value to read.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_read32(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint32_t *p_value);

/**
 * @brief Mandatory function used to write double word.
 * @param p_dev : pointer to the device instance
 * @param RegisterAdress : location of value to write.
 * @param value : value to write.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_write32(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint32_t value);

/**
 * @brief Mandatory function, used to wait during an amount of time. It must be
 * filled as it's used into the API.
 * @param p_dev : pointer to the device instance
 * @param delay_ms : Time to wait in ms.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_wait_ms(vl53lb_configuration_t *p_dev, uint32_t delay_ms);

/**
 * @brief Mandatory function, used to wait during an amount of time. It must be
 * filled as it's used into the API.
 * @param p_dev : pointer to the device instance
 * @param delay_us : Time to wait in micro seconds.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_wait_us(vl53lb_configuration_t *p_dev, uint32_t delay_us);

/**
 * @brief Mandatory function used to toggle a GPIO pin
 * @param p_dev : pointer to the device instance
 * @param num : GPIO number (seen from the platform, where the device's GPIO pin is connected)
 * @param value : value to write.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_write_gpio(vl53lb_configuration_t *p_dev, uint8_t num, uint8_t value);

/**
 * @brief Mandatory function used to read a GPIO pin
 * @param p_dev : pointer to the device instance
 * @param num : GPIO number (seen from the platform, where the device's GPIO pin is connected)
 * @param p_value : Pointer of value to read.
 * @return uint8_t : 0 if OK
 */

uint8_t vl53lb_read_gpio(vl53lb_configuration_t *p_dev, uint8_t num, uint8_t *p_value);

uint8_t vl53lb_wait8_for(vl53lb_configuration_t *p_dev, uint16_t address, uint8_t value);

uint8_t vl53lb_wait8_for_bitmask(vl53lb_configuration_t *p_dev, uint16_t address, uint8_t value, uint8_t mask);

/** @} VL53LB_Platform_group */

#ifdef __cplusplus
}
#endif

#endif /* _PLATFORM_H_ */
