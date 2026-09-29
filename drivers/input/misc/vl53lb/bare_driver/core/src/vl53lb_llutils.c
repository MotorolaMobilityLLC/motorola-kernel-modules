/******************************************************************************
 * This file is part of VL53LB Core Driver
 *
 * Copyright (C) 2026, STMicroelectronics
 * All Rights Reserved
 *
 *****************************************************************************/

/**
 * @file  vl53lb_llutils.c
 * @brief Low level utility functions
 */

#include "vl53lb_llutils.h"
#include "vl53lb_core.h"

vl53lb_error_t vl53lb_llutils_enter_host_accessmode(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t system_status;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_read8(p_dev, GO2HOST_STATUS__SYSTEM_STATUS, &system_status);
        if (status == VL53LB_ERROR_NONE) {
            if ((system_status & 2U) == 2U) {
                status = VL53LB_ERROR_HOST_NOT_SYNC;
                _LOG_TRACE_PRINT("\nUnexpected mcu_mode_active bit set 0x%x\n\n", system_status);
            } else {
                status = vl53lb_write8(p_dev, GO2HOST_MCU__ENABLE, 0x0);
                if (status == VL53LB_ERROR_NONE) {
                    status = vl53lb_write8(p_dev, GO1DBG__HOST_FULL_ACCESS_CTRL, 0x1);
                    if (status == VL53LB_ERROR_NONE) {
                        status = vl53lb_wait_us(p_dev, 100);
                    }
                }
            }
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_exit_host_accessmode(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO1DBG__HOST_FULL_ACCESS_CTRL, 0x0);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2HOST_MCU__ENABLE, 0x1);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_enable_fast_osc(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO1CRM_FAST_OSC_CTRL_0, 0x2);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait_ms(p_dev, 1);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_disable_fast_osc(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO1CRM_FAST_OSC_CTRL_0, 0x1);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait_ms(p_dev, 1);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_enter_go2_retention(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO2HOST_POWER__MANUAL_RETENTION, 0x01);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2HOST_POWER__MANUAL_RETENTION, 0x03);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_wait_ms(p_dev, 1);
            }
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_exit_go2_rentention(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write_gpio(p_dev, 2, 0);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait_us(p_dev, 50);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write_gpio(p_dev, 2, 1);
        }

        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait_us(p_dev, 1350);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait8_for_bitmask(p_dev, GO2HOST_STATUS__DEVICE_BOOT_STATUS, 0x04, 0x04);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write8(p_dev, GO2HOST_POWER__MANUAL_RETENTION, 0x00);
            }
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_exit_daisy_chain_mode(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO2HOST_GPIO__DAISY_CHAIN_GPIO_GATE, 0x00);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2GPIO_GPIO2__GO2_TEST_MUX_IN, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2HOST_GPIO__DAISY_CHAIN_MODE_EN, 0x00);
        }
        if (status != VL53LB_ERROR_NONE) {
            status = VL53LB_ERROR_CONTROL_INTERFACE;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_check_start_ranging(vl53lb_configuration_t *p_dev, uint8_t *p_started) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_started == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_started = 0;
        status = vl53lb_wait8_for_bitmask(p_dev, GO2HOST_STATUS__SYSTEM_STATUS, 0x06, 0x06);
        if (status == VL53LB_ERROR_NONE) {
            *p_started = 1;
        } else {
            status = VL53LB_ERROR_CONTROL_INTERFACE;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_check_stop_ranging(vl53lb_configuration_t *p_dev, uint8_t *p_stopped) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_stopped == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_stopped = 0;
        status = vl53lb_wait8_for(p_dev, GO2HOST_STATUS__SYSTEM_STATUS, 0x00);
        if (status == VL53LB_ERROR_NONE) {
            *p_stopped = 1;
        } else {
            status = VL53LB_ERROR_CONTROL_INTERFACE;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_nvm_power_up(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO1_NVM_CTRL__FRC, 0x01);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1CRM_CLK_GATES_EN_1, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__TURN_ON, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__PDN, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait8_for(p_dev, GO1_NVM_CTRL__DONE, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__TURN_ON, 0x00);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_llutils_nvm_power_down(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_write8(p_dev, GO1_NVM_CTRL__PDN, 0x00);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1CRM_CLK_GATES_EN_1, 0x00);
        }
        if (status != VL53LB_ERROR_NONE) {
            status = VL53LB_ERROR_CONTROL_INTERFACE;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}
