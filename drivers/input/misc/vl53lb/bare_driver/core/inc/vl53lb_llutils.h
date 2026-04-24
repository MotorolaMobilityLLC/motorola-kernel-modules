/**
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 *
 ******************************************************************************
 */

/**
 * @file  vl53lb_llutils.h
 * @brief Low level utility Functions definition
 */

#ifndef VL53LB_LLUTILS_H_
#define VL53LB_LLUTILS_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "platform.h"

/** @defgroup VL53LB_llutils_group VL53LB Low level features abstraction layer
 *  @brief VL53LB Low level features abstraction layer
 *  @{
 */

/**
 * @brief This function gives HOST access to the MCU interconnect, required for GO1 or GO2 read/write access
 * (may need to also enable the fast osc as go2 cfg bank requires
 * a free-running clock)
 * @param p_dev : instance of selected VL53LB sensor.
 * (required to access the GO2 CONFIG bank)
 * @return vl53lb_error_t : 0 if OK
 */

vl53lb_error_t vl53lb_llutils_enter_host_accessmode(vl53lb_configuration_t *p_dev);

/**
 * @brief This function gives back MCU access to the MCU interconnect
 * @param p_dev : instance of selected VL53LB sensor.
 * previoulsy in vl53lb_llutils_enter_full_accessmode() call
 * @return vl53lb_error_t : 0 if OK
 */

vl53lb_error_t vl53lb_llutils_exit_host_accessmode(vl53lb_configuration_t *p_dev);

/**
 * @brief This function enables fast osc, required for GO2 read/write access
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */
vl53lb_error_t vl53lb_llutils_enable_fast_osc(vl53lb_configuration_t *p_dev);

/**
 * @brief This function disables fast osc
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */
vl53lb_error_t vl53lb_llutils_disable_fast_osc(vl53lb_configuration_t *p_dev);

/**
 * @brief enter manual retention (GO2 powered, GO1 powered down)
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */

vl53lb_error_t vl53lb_llutils_enter_go2_retention(vl53lb_configuration_t *p_dev);
/**
 * @brief exit manual retention (GO2 powered, GO1 powered)
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */

vl53lb_error_t vl53lb_llutils_exit_go2_rentention(vl53lb_configuration_t *p_dev);

/**
 * @brief exit daisy chain mode (GPIO2 configured for stop/start)
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */

vl53lb_error_t vl53lb_llutils_exit_daisy_chain_mode(vl53lb_configuration_t *p_dev);

/**
 * @brief Check actual start of ranging
 * @param p_dev : instance of selected VL53LB sensor.
 * @param p_started : contains value 1 if started, else 0.
 * @return vl53lb_error_t : 0 if OK, else timeout
 */
vl53lb_error_t vl53lb_llutils_check_start_ranging(vl53lb_configuration_t *p_dev, uint8_t *p_started);

/**
 * @brief Check actual stop of ranging
 * @param p_dev : instance of selected VL53LB sensor.
 * @param p_stopped : contains value 1 if stopped, else 0.
 * @return vl53lb_error_t : 0 if OK, else timeout
 */
vl53lb_error_t vl53lb_llutils_check_stop_ranging(vl53lb_configuration_t *p_dev, uint8_t *p_stopped);

/**
 * @brief Power up the nvm (device shall be set in full host access prior to call it)
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */
vl53lb_error_t vl53lb_llutils_nvm_power_up(vl53lb_configuration_t *p_dev);

/**
 * @brief Power down the nvm (device shall be set in full host access prior to call it)
 * @param p_dev : instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK
 */
vl53lb_error_t vl53lb_llutils_nvm_power_down(vl53lb_configuration_t *p_dev);

/** @} VL53LB_llutils_group */

#ifdef __cplusplus
}
#endif

#endif /* VL53LB_LLUTILS_H_ */
