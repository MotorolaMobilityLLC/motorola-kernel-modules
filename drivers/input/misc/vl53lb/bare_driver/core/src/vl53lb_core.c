/******************************************************************************
 * This file is part of VL53LB Core Driver
 *
 * Copyright (C) 2026, STMicroelectronics
 * All Rights Reserved
 *
 *****************************************************************************/

/**
 * @file  vl53lb_core.c
 * @brief Functions implementation
 */

#include "vl53lb_core.h"
#include "vl53lb_llutils.h"

#define MIN_RANGING_FREQ 0x001A
#define MAX_RANGING_FREQ 0x3C00

#define MIN_INTEGRATION_TIME_SHORT_USEC  100U
#define MIN_INTEGRATION_TIME_MEDIUM_USEC 200U
#define MIN_INTEGRATION_TIME_LONG_USEC   400U
#define MAX_INTEGRATION_TIME_USEC        1000000U
#define MAX_TDITHER_MAX                  127U

#define DEFAULT_TINT       0x6E8C
#define DEFAULT_FRAME_RATE 0x1E00

#define IR_END_OF_SEQUENCE 0xFFFFFFFF

#define MAX_PEAK_RATE_THRESHOLD 0x3FFFFFFFU

#define bitset(byte, nbit)   ((byte) |= (1U << (nbit)))
#define bitclear(byte, nbit) ((byte) &= (__typeof__(byte))~(1U << (nbit)))
#define bitflip(byte, nbit)  ((byte) ^= (1U << (nbit)))
#define bitcheck(byte, nbit) ((byte) & (1U << (nbit)))

#define IS_IN_RANGE(value, min, max) ((((value) >= (min)) ? (((value) <= (max)) ? true : false) : false))
#define MIN_RNG_FREQ                 25U
#define MAX_RNG_FREQ                 0x3c00U

union vl53lb_result_packet_enables_u {
    uint8_t ubyte;
    struct {
        uint8_t histo_meta_data : 1;
        uint8_t rng_meta_data : 1;
        uint8_t rtn_hist_range : 1;
        uint8_t ref_hist_range : 1;
        uint8_t phase : 1;
        uint8_t sig_map : 1;
    };
};

union vl53lb_sram_raw_u {
    uint8_t ubyte;
    struct {
        uint8_t ref_intensity_map_data_en : 1;
        uint8_t ref_histogram_bin_data_en : 1;
        uint8_t rtn_intensity_map_data_en : 1;
        uint8_t rtn_histogram_bin_data_en : 1;
        uint8_t rtn_data_ctrl : 2;
        uint8_t spare_data_ctrl : 2;
    };
};

static vl53lb_error_t CalcResultPacketAddresses(uint8_t result_packet_enables, uint8_t hist_copy_en,
                                                uint16_t *p_lowest_addr, uint16_t *p_highest_addr);

static vl53lb_error_t nvm_subset_read(vl53lb_configuration_t *p_dev, uint8_t *p_data, uint8_t start_addr,
                                      uint8_t words_to_read, uint16_t bytes_to_copy);

static vl53lb_error_t _select_results(vl53lb_configuration_t *p_dev, vl53lb_range_packet_t *p_range_packet,
                                      uint16_t *p_size);

static inline uint64_t vl53lb_decode_uint64(const uint8_t *p_buff) {
    return ((uint64_t)p_buff[7] << 56) | ((uint64_t)p_buff[6] << 48) | ((uint64_t)p_buff[5] << 40) |
           ((uint64_t)p_buff[4] << 32) | ((uint64_t)p_buff[3] << 24) | ((uint64_t)p_buff[2] << 16) |
           ((uint64_t)p_buff[1] << 8) | ((uint64_t)p_buff[0]);
}

static inline uint32_t vl53lb_decode_uint32(const uint8_t *p_buff) {
    return ((uint32_t)p_buff[3] << 24) | ((uint32_t)p_buff[2] << 16) | ((uint32_t)p_buff[1] << 8) |
           ((uint32_t)p_buff[0]);
}

static inline int8_t vl53lb_decode_int8(const uint8_t *p_buff) {
    return (int8_t)p_buff[0];
}

static inline uint8_t vl53lb_decode_uint8(const uint8_t *p_buff) {
    return (uint8_t)p_buff[0];
}

static inline int16_t vl53lb_decode_int16(const uint8_t *p_buff) {
    uint16_t value = ((uint16_t)p_buff[1] << 8U) | (uint16_t)p_buff[0];
    return (int16_t)value;
}

static inline uint16_t vl53lb_decode_uint16(const uint8_t *p_buff) {
    return ((uint16_t)p_buff[1] << 8) | ((uint16_t)p_buff[0]);
}

static inline uint32_t vl53lb_decode_uint24(const uint8_t *p_buff) {
    return ((uint32_t)p_buff[2] << 16) | ((uint32_t)p_buff[1] << 8) | ((uint32_t)p_buff[0]);
}

vl53lb_error_t vl53lb_get_sw_version(vl53lb_version_t *p_sw_version) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_sw_version != NULL) {
        p_sw_version->major = VL53LB_VERSION_MAJOR;
        p_sw_version->minor = VL53LB_VERSION_MINOR;
        p_sw_version->patch = VL53LB_VERSION_PATCH;
    } else {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_is_alive(vl53lb_configuration_t *p_dev, uint8_t *p_is_alive) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t status_byte = 0;

    _LOG_FUNCTION_START("");

    if ((p_dev != NULL) && (p_is_alive != NULL)) {
        *p_is_alive = 0;
        status = vl53lb_read8(p_dev, GO2HOST_STATUS__DEVICE_BOOT_STATUS, &status_byte);
        if ((status == VL53LB_ERROR_NONE) && ((status_byte & 0x01U) == 0x01U)) {
            *p_is_alive = 1;
        }
    } else {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_set_sensor_address(vl53lb_configuration_t *p_dev, uint8_t new_address) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t val;
    uint8_t enable;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, 0x0450, &val);
            if (status == VL53LB_ERROR_NONE) {
                enable = (val & 0x80U) >> 7;
                val = new_address & 0x7FU;
                val = val | (enable << 7);
                status = vl53lb_write8(p_dev, 0x0450, val);
            }
        }
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_sensor_id(vl53lb_configuration_t *p_dev, uint32_t *p_sensor_id) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint32_t id;

    _LOG_FUNCTION_START("");

    if ((p_dev != NULL) && (p_sensor_id != NULL)) {
        status = vl53lb_read32(p_dev, VL53LB_REG_DEVICE_ID, &id);
        if (status == VL53LB_ERROR_NONE) {
            *p_sensor_id = id;
        } else {
            *p_sensor_id = 0xDEADBEEFU;
        }
    } else {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_sensor_uid(vl53lb_configuration_t *p_dev, uint64_t *p_sensor_uid) {
#define NVM_ADDRESS_UID 0x7EU
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_sensor_uid == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_sensor_uid = 0xDEADBEEFU;
        if (p_dev->data.cfg.die_data_read == 0U) {
            status = vl53lb_llutils_enter_host_accessmode(p_dev);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_llutils_enable_fast_osc(p_dev);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_llutils_nvm_power_up(p_dev);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write8(p_dev, GO1_NVM_CTRL__READ_WRITE, 0x01);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = nvm_subset_read(p_dev, p_dev->data.cfg.die_data, NVM_ADDRESS_UID, 2, 8);
            }
            if (status == VL53LB_ERROR_NONE) {
                p_dev->data.cfg.die_data_read = 1;
            }
            vl53lb_llutils_nvm_power_down(p_dev);
            vl53lb_llutils_disable_fast_osc(p_dev);
            vl53lb_llutils_exit_host_accessmode(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            *p_sensor_uid = vl53lb_decode_uint64(p_dev->data.cfg.die_data);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_test_version(vl53lb_configuration_t *p_dev, uint32_t *p_test_version) {
#define NVM_ADDRESS_TEST_VERSION 123U
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t nvm_data[4];

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_test_version == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_test_version = 0;
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_nvm_power_up(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__READ_WRITE, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = nvm_subset_read(p_dev, nvm_data, NVM_ADDRESS_TEST_VERSION, 1, 4);
        }
        if (status == VL53LB_ERROR_NONE) {
            *p_test_version = vl53lb_decode_uint32(nvm_data);
        }
        vl53lb_llutils_nvm_power_down(p_dev);
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_init(vl53lb_configuration_t *p_dev, vl53lb_init_param_t *p_init) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t boot_complete;
    uint8_t val8;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_init == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        p_dev->data.cfg.die_data_read = 0;
        p_dev->data.cfg.is_running = 0;
        p_dev->data.cfg.ranging_mode = VL53LB_RANGING_MODE_CONTINUOUS;
        p_dev->data.cfg.ranging_it = 0;
        p_dev->data.cfg.result_packet_enables = 0;
        p_dev->data.cfg.hist_copy_en = 0;
        p_dev->data.cfg.start_stop_gpio_not_reg = p_init->start_stop_use_gpio_not_reg;
        p_dev->data.cfg.integration_time_us = DEFAULT_TINT;
        p_dev->data.cfg.ranging_frequency_hz = DEFAULT_FRAME_RATE;
        p_dev->data.cfg.tdither_max = 0;
        p_dev->data.cfg.hist_pipe_rate_fractional_bits = 12;

        memset(p_dev->data.u.ir_buffer, 0xff, sizeof(p_dev->data.u.ir_buffer));

        /* check boot complete */
        boot_complete = 0;
        while ((status == VL53LB_ERROR_NONE) && (boot_complete == 0U)) {
            status = vl53lb_wait8_for_bitmask(p_dev, GO2HOST_STATUS__DEVICE_BOOT_STATUS, 0x0C, 0x0C);
            if (status == VL53LB_ERROR_NONE) {
                boot_complete = 1;
            } else {
                status = VL53LB_ERROR_HOST_NOT_SYNC;
            }
        }

        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_exit_daisy_chain_mode(p_dev);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write8(p_dev, GO2HOST_VDDIO__MANUAL_REG_CTRL, 0x01U);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write8(p_dev, GO2HOST_ANA__REG_BYPASS_MODE_CTRL, 0x00U);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_llutils_enter_host_accessmode(p_dev);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_llutils_enable_fast_osc(p_dev);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write8(p_dev, 0x0207, 0x02U);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_read8(p_dev, 0x0207, &val8);
                if (status == VL53LB_ERROR_NONE) {
                    if (val8 != 0x02U) {
                        status = VL53LB_ERROR_HOST_NOT_SYNC;
                    }
                }
            }
        }

        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_load_fw_patch(vl53lb_configuration_t *p_dev, uint16_t start_address, uint8_t *p_bytes,
                                    uint16_t size) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    _LOG_FUNCTION_START("");

    if ((p_dev != NULL) && (start_address > 0U) && (p_bytes != NULL) && (size > 0U)) {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write(p_dev, start_address, p_bytes, size);
        }
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    } else {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_load_config(vl53lb_configuration_t *p_dev, uint8_t *p_config, uint16_t size_config) {
#define RNG_MODE_OFFSET        (GO2CFG_UI__RANGE_MODE - GO2CFG_MCU__DEBUG_MODES)
#define UI__REPORT_MODE_OFFSET (GO2CFG_UI__REPORT_MODE - GO2CFG_MCU__DEBUG_MODES)
#define RPE_OFFSET             (GO2CFG_UI__RESULT_PACKET_ENABLES - GO2CFG_MCU__DEBUG_MODES)
#define HCE_OFFSET             (GO2CFG_UI__SRAM_RAW_HIST_COPY_EN - GO2CFG_MCU__DEBUG_MODES)
#define RATE_FRACT_OFFSET      (GO2CFG_HIST_PIPE_CFG__RATE_FRACTIONAL_BITS - GO2CFG_MCU__DEBUG_MODES)
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t spare = 0;
    uint8_t result_packet_enables = 0;
    uint8_t hist_copy_en = 0;
    uint16_t highest_address = 0;
    uint16_t lowest_address = 0;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_config == NULL) || (size_config != CONFIG_BUFFER_MAX_SIZE)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        result_packet_enables = p_config[RPE_OFFSET];
        hist_copy_en = p_config[HCE_OFFSET];
        status = CalcResultPacketAddresses(result_packet_enables, hist_copy_en, &lowest_address, &highest_address);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enter_host_accessmode(p_dev);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_llutils_enable_fast_osc(p_dev);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write(p_dev, GO2CFG_MCU__DEBUG_MODES, p_config, size_config);
            }

            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write16(p_dev, GO2HOST_UI__RESULT_END_ADDR, highest_address);
            }

            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_read8(p_dev, GO2CFG__SPARE_0, &spare);
                spare = spare | 0x08U;
                if (status == VL53LB_ERROR_NONE) {
                    status = vl53lb_write8(p_dev, GO2CFG__SPARE_0, spare);
                }
            }

            if (status == VL53LB_ERROR_NONE) {
                p_dev->data.cfg.ranging_mode = p_config[RNG_MODE_OFFSET];
                p_dev->data.cfg.ranging_it = p_config[UI__REPORT_MODE_OFFSET];
                p_dev->data.cfg.result_packet_enables = result_packet_enables;
                p_dev->data.cfg.hist_copy_en = hist_copy_en;
                p_dev->data.cfg.hist_pipe_rate_fractional_bits = p_config[RATE_FRACT_OFFSET];
                p_dev->data.cfg.highest_address = highest_address;
                p_dev->data.cfg.lowest_address = lowest_address;
            }

            vl53lb_llutils_disable_fast_osc(p_dev);
            vl53lb_llutils_exit_host_accessmode(p_dev);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_set_ranging_mode(vl53lb_configuration_t *p_dev, uint8_t ranging_mode,
                                       uint8_t start_stop_gpio_not_reg) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        switch (ranging_mode) {
        case VL53LB_RANGING_MODE_CONTINUOUS:
        case VL53LB_RANGING_MODE_SINGLE_SHOT:
        case VL53LB_RANGING_MODE_IR_TRANSMIT:
            break;
        case VL53LB_RANGING_MODE_AUTONOMOUS:
        case VL53LB_RANGING_MODE_ULOW_POWER:
            if (start_stop_gpio_not_reg != 1U) {
                status = VL53LB_ERROR_INVALID_ARGUMENT;
            }
            break;
        default:
            status = VL53LB_ERROR_INVALID_ARGUMENT;
            break;
        }

        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enter_host_accessmode(p_dev);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_llutils_enable_fast_osc(p_dev);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_write8(p_dev, GO2CFG_UI__RANGE_MODE, ranging_mode);
            }
            vl53lb_llutils_disable_fast_osc(p_dev);
            vl53lb_llutils_exit_host_accessmode(p_dev);
            if (status == VL53LB_ERROR_NONE) {
                p_dev->data.cfg.ranging_mode = ranging_mode;
                p_dev->data.cfg.start_stop_gpio_not_reg = start_stop_gpio_not_reg;
            }
        }
    }
    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_ranging_mode(vl53lb_configuration_t *p_dev, uint8_t *p_ranging_mode,
                                       uint8_t *p_start_stop_gpio_not_reg) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_ranging_mode == NULL) || (p_start_stop_gpio_not_reg == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_start_stop_gpio_not_reg = p_dev->data.cfg.start_stop_gpio_not_reg;
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, GO2CFG_UI__RANGE_MODE, p_ranging_mode);
        }
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
        if ((status == VL53LB_ERROR_NONE) && (*p_ranging_mode != p_dev->data.cfg.ranging_mode)) {
            status = VL53LB_ERROR_HOST_NOT_SYNC;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_set_timings(vl53lb_configuration_t *p_dev, uint32_t integration_time_us,
                                  uint16_t ranging_frequency_hz, uint8_t tdither_max) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else if (!IS_IN_RANGE(integration_time_us, MIN_INTEGRATION_TIME_SHORT_USEC, MAX_INTEGRATION_TIME_USEC)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else if (!IS_IN_RANGE(ranging_frequency_hz, MIN_RNG_FREQ, MAX_RNG_FREQ)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else if (tdither_max > MAX_TDITHER_MAX) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write32(p_dev, GO2CFG_TIMING__REQ_TINT, integration_time_us);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write16(p_dev, GO2CFG_TIMING__REQ_FRAME_RATE, ranging_frequency_hz);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2CFG_VCSEL_TIMING__TDITHER_MAX, tdither_max);
        }
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            p_dev->data.cfg.integration_time_us = integration_time_us;
            p_dev->data.cfg.ranging_frequency_hz = ranging_frequency_hz;
            p_dev->data.cfg.tdither_max = tdither_max;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_timings(vl53lb_configuration_t *p_dev, uint32_t *p_integration_time_us,
                                  uint16_t *p_ranging_frequency_hz, uint8_t *p_tdither_max) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_integration_time_us == NULL) || (p_ranging_frequency_hz == NULL) ||
        (p_tdither_max == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read32(p_dev, GO2CFG_TIMING__REQ_TINT, p_integration_time_us);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read16(p_dev, GO2CFG_TIMING__REQ_FRAME_RATE, p_ranging_frequency_hz);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, GO2CFG_VCSEL_TIMING__TDITHER_MAX, p_tdither_max);
        }
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            p_dev->data.cfg.integration_time_us = *p_integration_time_us;
            p_dev->data.cfg.ranging_frequency_hz = *p_ranging_frequency_hz;
            p_dev->data.cfg.tdither_max = *p_tdither_max;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_result_packet_addresses(vl53lb_configuration_t *p_dev, uint16_t *p_lowest_address,
                                                  uint16_t *p_highest_address) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_lowest_address == NULL) || (p_highest_address == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_lowest_address = p_dev->data.cfg.lowest_address;
        *p_highest_address = p_dev->data.cfg.highest_address;
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_result_end_addr(vl53lb_configuration_t *p_dev, uint16_t *p_end_address) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint16_t LastAddress;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_end_address == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_read16(p_dev, GO2HOST_UI__RESULT_END_ADDR, &LastAddress);
        if (status == VL53LB_ERROR_NONE) {
            *p_end_address = LastAddress;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_set_strongest_target(vl53lb_configuration_t *p_dev, uint8_t strongest) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t hist_mode;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, GO2CFG_HIST_PIPE_CFG__HIST_MODE, &hist_mode);
            if (status == VL53LB_ERROR_NONE) {
                if (strongest == 1U) {
                    bitset(hist_mode, 1);
                } else {
                    bitclear(hist_mode, 1);
                }
                status = vl53lb_write8(p_dev, GO2CFG_HIST_PIPE_CFG__HIST_MODE, hist_mode);
            }
        }
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_strongest_target(vl53lb_configuration_t *p_dev, uint8_t *p_strongest) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t hist_mode;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_strongest == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, GO2CFG_HIST_PIPE_CFG__HIST_MODE, &hist_mode);
            if ((status == VL53LB_ERROR_NONE) && ((hist_mode & 0x02U) == 0x2U)) {
                *p_strongest = 1;
            } else {
                *p_strongest = 0;
            }
        }
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }
    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_start_ranging(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t val8;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev is NULL\n\n");
    } else {
        if (p_dev->data.cfg.is_running == 1U) {
            status = VL53LB_ERROR_RANGING_ALREADY_STARTED;
            _LOG_TRACE_PRINT("\nRanging is already started\n\n");
        } else {
            status = vl53lb_read8(p_dev, GO2HOST_STATUS__SYSTEM_STATUS, &val8);
            if (status == VL53LB_ERROR_NONE) {
                if ((val8 & 2U) == 2U) {
                    status = VL53LB_ERROR_HOST_NOT_SYNC;
                    _LOG_TRACE_PRINT("\nUnexpected mcu_mode_active bit set 0x%x\n\n", val8);
                } else {
                    if (p_dev->data.cfg.start_stop_gpio_not_reg) {
                        status = vl53lb_write_gpio(p_dev, 2, 0);
                        if (status == VL53LB_ERROR_NONE) {
                            vl53lb_wait_us(p_dev, 100);
                            status = vl53lb_write_gpio(p_dev, 2, 1);
                        }
                    } else {
                        status = vl53lb_write8(p_dev, GO2HOST_INT__RANGE_START_STOP, 0x1);
                    }
                    if (status == VL53LB_ERROR_NONE) {
                        status = vl53lb_llutils_check_start_ranging(p_dev, &val8);
                        if (status == VL53LB_ERROR_NONE) {
                            if (val8 == 0U) {
                                status = VL53LB_ERROR_START_RANGING_FAILED;
                                _LOG_TRACE_PRINT("\nStart Ranging failed\n\n");
                            } else {
                                p_dev->data.cfg.is_running = 1;
                            }
                        }
                    }
                }
            }
        }
    }
    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_stop_ranging(vl53lb_configuration_t *p_dev) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t val8;
    uint8_t mcu_active;
    uint8_t status_error_flag;
    uint8_t loops = 0;
    uint16_t Value;
    uint8_t data_status;
    bool device_has_stopped = false;

    _LOG_FUNCTION_START("");

    if (p_dev == NULL) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev is NULL\n\n");
    } else {
        if (p_dev->data.cfg.is_running == 0U) {
            status = VL53LB_ERROR_RANGING_ALREADY_STOPPED;
            _LOG_TRACE_PRINT("\nRanging is already stopped\n\n");

        } else {
            if (p_dev->data.cfg.start_stop_gpio_not_reg) {
                status = vl53lb_write_gpio(p_dev, 2, 0);
                if (status == VL53LB_ERROR_NONE) {
                    vl53lb_wait_us(p_dev, 100);
                    status = vl53lb_write_gpio(p_dev, 2, 1);
                }
            } else {
                status = vl53lb_write8(p_dev, GO2HOST_INT__RANGE_START_STOP, 0x1);
            }
        }
        if (status != VL53LB_ERROR_NONE) {
            _LOG_TRACE_PRINT("\nStop command failed status %d\n\n", status);
        }
        if (status == VL53LB_ERROR_NONE) {
            loops = 0;
            do {
                status = vl53lb_read8(p_dev, GO2HOST_STATUS__SYSTEM_STATUS, &val8);
                if (status != VL53LB_ERROR_NONE) {
                    vl53lb_wait_us(p_dev, 1350);
                }
                loops++;
            } while ((status != VL53LB_ERROR_NONE) && (loops < 5U));
            if (status != VL53LB_ERROR_NONE) {
                status = VL53LB_ERROR_STOP_RANGING_FAILED;
                _LOG_TRACE_PRINT("\nStop Ranging failed to read system status register\n\n");
            } else {
                mcu_active = (val8 & 2U);
                if (mcu_active == 2U) {
                    status = vl53lb_read16(p_dev, p_dev->data.cfg.highest_address, &Value);
                    vl53lb_wait_us(p_dev, 100);
                    if (status == VL53LB_ERROR_NONE) {
                        loops = 0;
                        do {
                            status = vl53lb_read8(p_dev, GO2HOST_STATUS__SYSTEM_STATUS, &val8);
                            if (status != VL53LB_ERROR_NONE) {
                                vl53lb_wait_us(p_dev, 100);
                            } else {
                                mcu_active = (val8 & 2U);
                            }
                            loops++;
                        } while ((mcu_active == 2U) && (loops < 5U));
                        if (mcu_active == 2U) {
                            _LOG_TRACE_PRINT("\nStatus register indicates device is still active\n\n");
                            status = VL53LB_ERROR_NEED_FOR_XSHUT_RESET;
                        } else {
                            device_has_stopped = true;
                        }
                    } else {
                        _LOG_TRACE_PRINT("\nStop Ranging failed to read end of result packet\n\n");
                        status = VL53LB_ERROR_STOP_RANGING_FAILED;
                    }
                } else {
                    device_has_stopped = true;
                }
                if (device_has_stopped) {
                    status = vl53lb_read8(p_dev, GO1RSLRO_RNG_META_DATA__STATUS, &data_status);
                    if (status == VL53LB_ERROR_NONE) {
                        status_error_flag = (data_status & 2U);
                        if (status_error_flag == 2U) {
                            _LOG_TRACE_PRINT(
                                "\nError bit set in result packet, need for error clearing by cycling retention\n\n");
                            status = VL53LB_ERROR_NEED_CYCLE_RETENTION;
                        } else {
                            status = vl53lb_read16(p_dev, p_dev->data.cfg.highest_address, &Value);
                            if (status == VL53LB_ERROR_NONE) {
                                p_dev->data.cfg.is_running = 0;
                            } else {
                                _LOG_TRACE_PRINT("\nStop Ranging failed to read end of result packet, last step\n\n");
                                status = VL53LB_ERROR_STOP_RANGING_FAILED;
                            }
                        }
                    } else {
                        _LOG_TRACE_PRINT("\nStop Ranging failed to read packet error bits\n\n");
                        status = VL53LB_ERROR_STOP_RANGING_FAILED;
                    }
                }
            }
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_check_data_ready(vl53lb_configuration_t *p_dev, uint8_t *p_data_ready) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t data_status;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_data_ready == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev or p_data_ready is NULL\n\n");
    } else {
        *p_data_ready = 0;
        status = vl53lb_read8(p_dev, GO1RSLRO_RNG_META_DATA__STATUS, &data_status);
        if ((status == VL53LB_ERROR_NONE) && ((data_status & 4U) == 4U)) {
            *p_data_ready = 1;
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

static vl53lb_error_t populate_ranging_data(vl53lb_ranging_data_t *p_ranging_data, uint8_t *p_src) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
#ifdef VL53LB_ENABLE_CHECK_CRC
    int16_t i = 0;
    uint8_t rng_meta_chk_sum = 0;
    uint8_t rng_meta_read_chk_sum = 0;
    uint8_t rtn_hist_chk_sum = 0;
    uint8_t rtn_hist_read_chk_sum = 0;
#endif

    p_ranging_data->status = vl53lb_decode_uint8(&p_src[0]);
    p_ranging_data->error_code = vl53lb_decode_uint8(&p_src[1]);
    p_ranging_data->warn_code = vl53lb_decode_uint8(&p_src[2]);
    p_ranging_data->stream_count = vl53lb_decode_uint8(&p_src[3]);

    p_ranging_data->silicon_temperature_start_degc = vl53lb_decode_int8(&p_src[14]);
    p_ranging_data->silicon_temperature_end_degc = vl53lb_decode_int8(&p_src[15]);

#ifdef VL53LB_ENABLE_CHECK_CRC
    rng_meta_read_chk_sum = vl53lb_decode_uint8(&p_src[16]);
    for (i = 2; i < 16; i++) {
        rng_meta_chk_sum ^= p_src[i];
    }
#endif

    p_ranging_data->distance_mm = vl53lb_decode_int16(&p_src[17]);
    p_ranging_data->confidence = vl53lb_decode_uint16(&p_src[19]);
    p_ranging_data->distance_source = vl53lb_decode_uint8(&p_src[21]);
    p_ranging_data->distance_first_edge_mm = vl53lb_decode_int16(&p_src[22]);
    p_ranging_data->confidence_first_edge = vl53lb_decode_uint16(&p_src[24]);
    p_ranging_data->signal_rate_mcps = vl53lb_decode_uint32(&p_src[26]);
    p_ranging_data->ambient_rate_mcps = vl53lb_decode_uint32(&p_src[30]);
    p_ranging_data->spad_count = vl53lb_decode_uint16(&p_src[34]);
    p_ranging_data->rate_fractional_bits = vl53lb_decode_uint8(&p_src[36]);

#ifdef VL53LB_ENABLE_CHECK_CRC
    rtn_hist_read_chk_sum = vl53lb_decode_uint8(&p_src[37]);
    for (i = 17; i < 37; i++) {
        rtn_hist_chk_sum ^= p_src[i];
    }
    if ((rtn_hist_chk_sum != rtn_hist_read_chk_sum) || (rng_meta_chk_sum != rng_meta_read_chk_sum)) {
        status = VL53LB_ERROR_BAD_CHKSUM;
    }
#endif

    return status;
}

vl53lb_error_t vl53lb_get_ranging_data(vl53lb_configuration_t *p_dev, vl53lb_ranging_data_t *p_ranging_data) {
#define SIZE_TO_READ GO1RSLRO_RTN_HIST_RANGE__CRC - GO1RSLRO_RNG_META_DATA__STATUS + 1U
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint16_t LastAddressWord;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_ranging_data == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev or p_ranging_data is NULL\n\n");
    } else {
        memset(p_ranging_data, 0, sizeof(vl53lb_ranging_data_t));

        status = vl53lb_read(p_dev, GO1RSLRO_RNG_META_DATA__STATUS, p_dev->data.u.read_buffer, SIZE_TO_READ);
        if (status == VL53LB_ERROR_NONE) {
            status = populate_ranging_data(p_ranging_data, p_dev->data.u.read_buffer);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read16(p_dev, p_dev->data.cfg.highest_address, &LastAddressWord);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_histogram_data(vl53lb_configuration_t *p_dev, vl53lb_histogram_data_t *p_histogram_data) {
#define HISTO_SIZE_TO_READ    (GO1RSLRO_HISTO_META_DATA__CRC - GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER + 1U)
#define RTN_CRC_INDEX         (GO1RSLRO_SRAM__HISTO_RTN_CRC - GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER)
#define META_CRC_INDEX        (GO1RSLRO_HISTO_META_DATA__CRC - GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER)
#define META_DATA_START_INDEX (GO1RSLRO_HISTO_META_DATA__BIN_WIDTH_MM - GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER)
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t *p_buff;
#ifdef VL53LB_ENABLE_CHECK_CRC
    uint8_t histo_rtn_crc;
    uint8_t computed_rtn_crc;
    uint8_t histo_meta_data_crc;
    uint8_t computed_histo_meta_data_crc;
#endif
    uint16_t i, index;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_histogram_data == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev or p_histogram_data is NULL\n\n");
    } else {
        p_buff = p_dev->data.u.read_buffer;
        status = vl53lb_read(p_dev, GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER, p_buff, HISTO_SIZE_TO_READ);
        if (status == VL53LB_ERROR_NONE) {
            p_histogram_data->ambient_counter = vl53lb_decode_uint32(&p_buff[0]);
#ifdef VL53LB_ENABLE_CHECK_CRC
            computed_rtn_crc = p_buff[0] ^ p_buff[1] ^ p_buff[2] ^ p_buff[3];
            for (i = 0U; i < VL53LB_HISTOGRAM_NB_BINS; i++) {
                p_histogram_data->rtn_hist_bins[i] = vl53lb_decode_uint24(&p_buff[4U + (i * 3U)]);
                computed_rtn_crc =
                    computed_rtn_crc ^ p_buff[4U + (i * 3U)] ^ p_buff[5U + (i * 3U)] ^ p_buff[6U + (i * 3U)];
            }
            histo_rtn_crc = vl53lb_decode_uint8(&p_buff[RTN_CRC_INDEX]);
#else
            for (i = 0U; i < VL53LB_HISTOGRAM_NB_BINS; i++) {
                p_histogram_data->rtn_hist_bins[i] = vl53lb_decode_uint24(&p_buff[4U + (i * 3U)]);
            }
#endif
            index = META_DATA_START_INDEX;
            p_histogram_data->bin_width_mm = vl53lb_decode_uint16(&p_buff[index]);
            index += 2U;
            p_histogram_data->bin_duration_us = vl53lb_decode_uint32(&p_buff[index]);
            index += 4U;
            p_histogram_data->amb_duration_us = vl53lb_decode_uint32(&p_buff[index]);
            index += 4U;
            p_histogram_data->rng_duration_us = vl53lb_decode_uint32(&p_buff[index]);
            index += 4U;
            p_histogram_data->pk_duration_us = vl53lb_decode_uint32(&p_buff[index]);
            index += 4U;
            p_histogram_data->amb_events_per_bin_scaler = vl53lb_decode_uint24(&p_buff[index]);
            index += 3U;
#ifdef VL53LB_ENABLE_CHECK_CRC
            histo_meta_data_crc = vl53lb_decode_uint8(&p_buff[index]);
#endif

#ifdef VL53LB_ENABLE_CHECK_CRC
            computed_histo_meta_data_crc = 0;
            for (i = META_DATA_START_INDEX; i < (META_CRC_INDEX + 1U); i++) {
                computed_histo_meta_data_crc ^= p_dev->data.u.read_buffer[i];
            }

            if ((computed_rtn_crc != histo_rtn_crc) || (computed_histo_meta_data_crc != histo_meta_data_crc)) {
                status = VL53LB_ERROR_BAD_CHKSUM;
            }
#endif
        }
    }
    _LOG_FUNCTION_END(status);

    return status;
}

static uint8_t _crc_check_is_bad(uint8_t *p_data, uint16_t bytes_to_read, uint8_t expected_crc) {
#ifdef VL53LB_ENABLE_CHECK_CRC
    uint8_t crc = 0;
    uint16_t i;

    for (i = 0; i < bytes_to_read; i++) {
        crc ^= p_data[i];
    }

    return (crc != expected_crc) ? 1U : 0U;
#else
    (void)p_data;
    (void)bytes_to_read;
    (void)expected_crc;
    return 0U;
#endif
}

static vl53lb_error_t _select_results(vl53lb_configuration_t *p_dev, vl53lb_range_packet_t *p_range_packet,
                                      uint16_t *p_size) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t *p_data;
    uint16_t bytes_to_read;
    const uint8_t *buffer = p_dev->data.u.read_buffer;
    const uint16_t buffer_base = GO1HISTRM_INT_MAP__SPARE_0;
    union vl53lb_result_packet_enables_u rpe;
    union vl53lb_sram_raw_u hce;
    uint8_t int_map_ref_crc_error = 0;
    uint8_t int_map_rtn_crc_error = 0;
    uint8_t hist_ref_crc_error = 0;
    uint8_t hist_rtn_crc_error = 0;
    uint8_t hist_meta_data_crc_error = 0;
    uint8_t rng_meta_data_crc_error = 0;
    uint8_t rtn_hist_range_crc_error = 0;
    uint8_t ref_hist_range_crc_error = 0;
    uint8_t phase_crc_error = 0;
    uint8_t int_map_crc_error = 0;

    _LOG_FUNCTION_START("");

    rpe.ubyte = p_dev->data.cfg.result_packet_enables;
    hce.ubyte = p_dev->data.cfg.hist_copy_en;

    bytes_to_read = 0;
    p_data = &(p_range_packet->data[0]);

    if (hce.spare_data_ctrl != 0u) {
        bytes_to_read = 64;
        memcpy(p_data, buffer + (GO1HISTRM_INT_MAP__SPARE_0 - buffer_base), bytes_to_read);
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (hce.ref_intensity_map_data_en != 0u) {
        bytes_to_read = 4 * 4;
        memcpy(p_data, buffer + (GO1HISTRM_INT_MAP__REF_AMBIENT_EVENTS_AFE_9 - buffer_base), bytes_to_read);
        int_map_ref_crc_error =
            _crc_check_is_bad(p_data, bytes_to_read, buffer[(GO1RSLRO_SRAM__INT_MAP_REF_CRC - buffer_base)]);
        if (int_map_ref_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nReference Intensity Map CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (hce.rtn_intensity_map_data_en != 0u) {
        bytes_to_read = 18 * 4;
        memcpy(p_data, buffer + (GO1HISTRM_INT_MAP__RTN_AMBIENT_EVENTS_AFE_0 - buffer_base), bytes_to_read);
        int_map_rtn_crc_error =
            _crc_check_is_bad(p_data, bytes_to_read, buffer[(GO1RSLRO_SRAM__INT_MAP_RTN_CRC - buffer_base)]);
        if (int_map_rtn_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nReturn Intensity Map CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (hce.ref_histogram_bin_data_en != 0u) {
        bytes_to_read = 4 + (32 * 3);
        memcpy(p_data, buffer + (GO1HISTRM_REF_HISTO__REF_AMBIENT_COUNTER - buffer_base), bytes_to_read);
        hist_ref_crc_error =
            _crc_check_is_bad(p_data, bytes_to_read, buffer[(GO1RSLRO_SRAM__HISTO_REF_CRC - buffer_base)]);
        if (hist_ref_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nReference Histogram CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (hce.rtn_histogram_bin_data_en != 0u) {
        bytes_to_read = 4 + (128 * 3);
        memcpy(p_data, buffer + (GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER - buffer_base), bytes_to_read);
        hist_rtn_crc_error =
            _crc_check_is_bad(p_data, bytes_to_read, buffer[(GO1RSLRO_SRAM__HISTO_RTN_CRC - buffer_base)]);
        if (hist_rtn_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nReturn Histogram CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    bytes_to_read = 1;
    memcpy(p_data, buffer + (GO1RSLRO_SRAM__INT_MAP_REF_CRC - buffer_base), bytes_to_read);
    p_data += bytes_to_read;
    *p_size += bytes_to_read;

    bytes_to_read = 1;
    memcpy(p_data, buffer + (GO1RSLRO_SRAM__INT_MAP_RTN_CRC - buffer_base), bytes_to_read);
    p_data += bytes_to_read;
    *p_size += bytes_to_read;

    if (hce.ref_histogram_bin_data_en != 0u) {
        bytes_to_read = 1;
        memcpy(p_data, buffer + (GO1RSLRO_SRAM__HISTO_REF_CRC - buffer_base), bytes_to_read);
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (hce.rtn_histogram_bin_data_en != 0u) {
        bytes_to_read = 1;
        memcpy(p_data, buffer + (GO1RSLRO_SRAM__HISTO_RTN_CRC - buffer_base), bytes_to_read);
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (rpe.histo_meta_data != 0u) {
        bytes_to_read = 23;
        memcpy(p_data, buffer + (GO1RSLRO_HISTO_META_DATA__BIN_WIDTH_MM - buffer_base), bytes_to_read);
        hist_meta_data_crc_error = _crc_check_is_bad(p_data, bytes_to_read - (uint16_t)1U,
                                                     buffer[(GO1RSLRO_HISTO_META_DATA__CRC - buffer_base)]);
        if (hist_meta_data_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nHistogram Meta Data CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (rpe.rng_meta_data != 0u) {
        bytes_to_read = 17;
        memcpy(p_data, buffer + (GO1RSLRO_RNG_META_DATA__STATUS - buffer_base), bytes_to_read);
        rng_meta_data_crc_error = _crc_check_is_bad(p_data + 2, bytes_to_read - (uint16_t)3U,
                                                    buffer[(GO1RSLRO_RNG_META_DATA__CRC - buffer_base)]);
        if (rng_meta_data_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nRanging Meta Data CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (rpe.rtn_hist_range != 0u) {
        bytes_to_read = 21;
        memcpy(p_data, buffer + (GO1RSLRO_RTN_HIST_RANGE__MEDIAN_RANGE_MM - buffer_base), bytes_to_read);
        rtn_hist_range_crc_error = _crc_check_is_bad(p_data, bytes_to_read - (uint16_t)1U,
                                                     buffer[(GO1RSLRO_RTN_HIST_RANGE__CRC - buffer_base)]);
        if (rtn_hist_range_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nReturn Histogram Range CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (rpe.ref_hist_range != 0u) {
        bytes_to_read = 15;
        memcpy(p_data, buffer + (GO1RSLRO_REF_HIST_RANGE__MEDIAN_RANGE_SNR - buffer_base), bytes_to_read);
        ref_hist_range_crc_error = _crc_check_is_bad(p_data, bytes_to_read - (uint16_t)1U,
                                                     buffer[(GO1RSLRO_REF_HIST_RANGE__CRC - buffer_base)]);
        if (ref_hist_range_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nReference Histogram Range CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (rpe.phase != 0u) {
        bytes_to_read = 17;
        memcpy(p_data, buffer + (GO1RSLRO_PHASE__RTN_MEDIAN_PHASE - buffer_base), bytes_to_read);
        phase_crc_error =
            _crc_check_is_bad(p_data, bytes_to_read - (uint16_t)1U, buffer[(GO1RSLRO_PHASE__CRC - buffer_base)]);
        if (phase_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nPhase CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        p_data += bytes_to_read;
        *p_size += bytes_to_read;
    }

    if (rpe.sig_map != 0u) {
        bytes_to_read = 111;
        memcpy(p_data, buffer + (GO1RSLRO_INT_MAP__REF_AMBIENT_RATE_MCPS_AFE_9 - buffer_base), bytes_to_read);
        int_map_crc_error =
            _crc_check_is_bad(p_data, bytes_to_read - (uint16_t)1U, buffer[(GO1RSLRO_INT_MAP__CRC - buffer_base)]);
        if (int_map_crc_error != 0u) {
            _LOG_TRACE_PRINT("\nIntensity Map CRC error\n\n");
            status = VL53LB_ERROR_BAD_CHKSUM;
        }
        *p_size += bytes_to_read;
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_range_packet(vl53lb_configuration_t *p_dev, vl53lb_range_packet_t *p_range_packet,
                                       uint16_t *p_size) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint16_t low, high;
    uint16_t size;
    uint16_t LastAddressWord;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_range_packet == NULL) || (p_size == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev %x or p_range_packet %x or p_size %x is NULL\n\n", (uint32_t)p_dev,
                         (uint32_t)p_range_packet, (uint32_t)p_size);
    } else {
        *p_size = 0;
        status = vl53lb_read(p_dev, GO1HISTRM_INT_MAP__SPARE_0, (uint8_t *)(p_dev->data.u.read_buffer),
                             sizeof(p_dev->data.u.read_buffer));
        if (status == VL53LB_ERROR_NONE) {
            low = p_dev->data.cfg.lowest_address;
            if (low < GO1HISTRM_INT_MAP__SPARE_0) {
                low = GO1HISTRM_INT_MAP__SPARE_0;
            }
            high = p_dev->data.cfg.highest_address;
            if (high > GO1RSLRO_INT_MAP__CRC) {
                high = GO1RSLRO_INT_MAP__CRC;
            }
            size = high - low;
            size++;
            if (size > RAW_RANGING_MAX_SIZE) {
                status = VL53LB_ERROR_INVALID_ARGUMENT;
                _LOG_TRACE_PRINT("\nInvalid configuration: size %d exceeds RAW_RANGING_MAX_SIZE\n\n", size);
            } else {
                status = _select_results(p_dev, p_range_packet, p_size);
                if (status == VL53LB_ERROR_NONE) {
                    if (high != p_dev->data.cfg.highest_address) {
                        status = vl53lb_read16(p_dev, p_dev->data.cfg.highest_address, &LastAddressWord);
                        if (status != VL53LB_ERROR_NONE) {
                            _LOG_TRACE_PRINT("\nError reading end address status=%d\n\n", status);
                        }
                    }
                }
            }
        } else {
            _LOG_TRACE_PRINT("\\nError reading range packet status=%d\\n\\n", status);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

static vl53lb_error_t CalcResultPacketAddresses(uint8_t result_packet_enables, uint8_t hist_copy_en,
                                                uint16_t *p_lowest_addr, uint16_t *p_highest_addr) {
#define check_copy_ref_intensity_map_data_en(byte) (bitcheck(byte, 0))
#define check_copy_ref_histogram_bin_data_en(byte) (bitcheck(byte, 1))
#define check_copy_rtn_intensity_map_data_en(byte) (bitcheck(byte, 2))
#define check_copy_rtn_histogram_bin_data_en(byte) (bitcheck(byte, 3))

    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint16_t lowest_addr;
    uint16_t highest_addr;

    lowest_addr = 0xffff;
    highest_addr = 0x0000;

    if (bitcheck(result_packet_enables, 0)) {
        if (check_copy_ref_intensity_map_data_en(hist_copy_en)) {
            lowest_addr = (lowest_addr > GO1HISTRM_INT_MAP__REF_AMBIENT_EVENTS_AFE_9)
                              ? GO1HISTRM_INT_MAP__REF_AMBIENT_EVENTS_AFE_9
                              : lowest_addr;
        }
        if (check_copy_rtn_intensity_map_data_en(hist_copy_en)) {
            lowest_addr = (lowest_addr > GO1HISTRM_INT_MAP__RTN_AMBIENT_EVENTS_AFE_0)
                              ? GO1HISTRM_INT_MAP__RTN_AMBIENT_EVENTS_AFE_0
                              : lowest_addr;
        }
        if (check_copy_ref_histogram_bin_data_en(hist_copy_en)) {
            lowest_addr = (lowest_addr > GO1HISTRM_REF_HISTO__REF_AMBIENT_COUNTER)
                              ? GO1HISTRM_REF_HISTO__REF_AMBIENT_COUNTER
                              : lowest_addr;
        }
        if (check_copy_rtn_histogram_bin_data_en(hist_copy_en)) {
            lowest_addr = (lowest_addr > GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER)
                              ? GO1HISTRM_RTN_HISTO__RTN_AMBIENT_COUNTER
                              : lowest_addr;
        }
    }

    if (bitcheck(result_packet_enables, 0)) {
        lowest_addr = (lowest_addr > GO1RSLRO_HISTO_META_DATA__BIN_WIDTH_MM) ? GO1RSLRO_HISTO_META_DATA__BIN_WIDTH_MM
                                                                             : lowest_addr;
    }
    if (bitcheck(result_packet_enables, 1)) {
        lowest_addr = (lowest_addr > GO1RSLRO_RNG_META_DATA__STATUS) ? GO1RSLRO_RNG_META_DATA__STATUS : lowest_addr;
    }
    if (bitcheck(result_packet_enables, 2)) {
        lowest_addr = (lowest_addr > GO1RSLRO_RTN_HIST_RANGE__MEDIAN_RANGE_MM)
                          ? GO1RSLRO_RTN_HIST_RANGE__MEDIAN_RANGE_MM
                          : lowest_addr;
    }
    if (bitcheck(result_packet_enables, 3)) {
        lowest_addr = (lowest_addr > GO1RSLRO_REF_HIST_RANGE__MEDIAN_RANGE_SNR)
                          ? GO1RSLRO_REF_HIST_RANGE__MEDIAN_RANGE_SNR
                          : lowest_addr;
    }
    if (bitcheck(result_packet_enables, 4)) {
        lowest_addr = (lowest_addr > GO1RSLRO_PHASE__RTN_MEDIAN_PHASE) ? GO1RSLRO_PHASE__RTN_MEDIAN_PHASE : lowest_addr;
    }
    if (bitcheck(result_packet_enables, 5)) {
        lowest_addr = (lowest_addr > GO1RSLRO_INT_MAP__REF_AMBIENT_RATE_MCPS_AFE_9)
                          ? GO1RSLRO_INT_MAP__REF_AMBIENT_RATE_MCPS_AFE_9
                          : lowest_addr;
    }

    if (bitcheck(result_packet_enables, 0)) {
        if (check_copy_ref_intensity_map_data_en(hist_copy_en)) {
            highest_addr =
                (highest_addr < GO1RSLRO_SRAM__INT_MAP_REF_CRC) ? GO1RSLRO_SRAM__INT_MAP_REF_CRC : highest_addr;
        }

        if (check_copy_rtn_intensity_map_data_en(hist_copy_en)) {
            highest_addr =
                (highest_addr < GO1RSLRO_SRAM__INT_MAP_RTN_CRC) ? GO1RSLRO_SRAM__INT_MAP_RTN_CRC : highest_addr;
        }
        if (check_copy_ref_histogram_bin_data_en(hist_copy_en)) {
            highest_addr = (highest_addr < GO1RSLRO_SRAM__HISTO_REF_CRC) ? GO1RSLRO_SRAM__HISTO_REF_CRC : highest_addr;
        }
        if (check_copy_rtn_histogram_bin_data_en(hist_copy_en)) {
            highest_addr = (highest_addr < GO1RSLRO_SRAM__HISTO_RTN_CRC) ? GO1RSLRO_SRAM__HISTO_RTN_CRC : highest_addr;
        }
    }

    if (bitcheck(result_packet_enables, 0)) {
        highest_addr = (highest_addr < GO1RSLRO_HISTO_META_DATA__CRC) ? GO1RSLRO_HISTO_META_DATA__CRC : highest_addr;
    }
    if (bitcheck(result_packet_enables, 1)) {
        highest_addr = (highest_addr < GO1RSLRO_RNG_META_DATA__CRC) ? GO1RSLRO_RNG_META_DATA__CRC : highest_addr;
    }
    if (bitcheck(result_packet_enables, 2)) {
        highest_addr = (highest_addr < GO1RSLRO_RTN_HIST_RANGE__CRC) ? GO1RSLRO_RTN_HIST_RANGE__CRC : highest_addr;
    }
    if (bitcheck(result_packet_enables, 3)) {
        highest_addr = (highest_addr < GO1RSLRO_REF_HIST_RANGE__CRC) ? GO1RSLRO_REF_HIST_RANGE__CRC : highest_addr;
    }
    if (bitcheck(result_packet_enables, 4)) {
        highest_addr = (highest_addr < GO1RSLRO_PHASE__CRC) ? GO1RSLRO_PHASE__CRC : highest_addr;
    }
    if (bitcheck(result_packet_enables, 5)) {
        highest_addr = (highest_addr < GO1RSLRO_INT_MAP__CRC) ? GO1RSLRO_INT_MAP__CRC : highest_addr;
    }

    if (highest_addr < lowest_addr) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        *p_lowest_addr = lowest_addr;
        *p_highest_addr = highest_addr;
    }

    return status;
}

vl53lb_error_t vl53lb_set_ir_sequences(vl53lb_configuration_t *p_dev, uint32_t *p_data, uint16_t size) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    if ((p_dev == NULL) || (p_data == NULL) || (size == 0U) || (size > IR_BUFFER_MAX_SIZE)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT(
            "\nInvalid argument: p_dev or p_data is NULL or size is 0 or larger than IR_BUFFER_MAX_SIZE\n\n");
    }
    if (status == VL53LB_ERROR_NONE) {
        memcpy(p_dev->data.u.ir_buffer, p_data, size * sizeof(uint32_t));
    }

    return status;
}

vl53lb_error_t vl53lb_run_ir_sequence(vl53lb_configuration_t *p_dev, uint16_t index, uint16_t *p_last) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint32_t pulse_width;
    uint32_t actual_delay;
    uint32_t loops;
    uint32_t *buffer;

    if ((p_dev == NULL) || (p_last == NULL)) {
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev or p_last is NULL\n\n");
        return VL53LB_ERROR_INVALID_ARGUMENT;
    }
    *p_last = index;
    buffer = p_dev->data.u.ir_buffer;
    if (index > (IR_BUFFER_MAX_SIZE - 4U)) {
        return VL53LB_ERROR_INVALID_ARGUMENT;
    }
    pulse_width = buffer[index++];

    if ((pulse_width < 1U) || (pulse_width == IR_END_OF_SEQUENCE)) {
        return VL53LB_ERROR_INVALID_ARGUMENT;
    }

    actual_delay = buffer[index++];
    loops = 0;
    while ((actual_delay != IR_END_OF_SEQUENCE) && (index < IR_BUFFER_MAX_SIZE) && (status == VL53LB_ERROR_NONE)) {
        if ((loops % 2U) == 0UL) {
            status = vl53lb_write_gpio(p_dev, 2, 0);
            if (status != VL53LB_ERROR_NONE) {
                break;
            }
            status = vl53lb_wait_us(p_dev, pulse_width);
            if (status != VL53LB_ERROR_NONE) {
                break;
            }
            status = vl53lb_write_gpio(p_dev, 2, 1);
            if (status != VL53LB_ERROR_NONE) {
                break;
            }
        }
        status = vl53lb_wait_us(p_dev, actual_delay);
        if (status != VL53LB_ERROR_NONE) {
            break;
        }
        if ((loops % 2U) == 0UL) {
            status = vl53lb_write_gpio(p_dev, 2, 0);
            if (status != VL53LB_ERROR_NONE) {
                break;
            }
            status = vl53lb_wait_us(p_dev, pulse_width);
            if (status != VL53LB_ERROR_NONE) {
                break;
            }
            status = vl53lb_write_gpio(p_dev, 2, 1);
            if (status != VL53LB_ERROR_NONE) {
                break;
            }
        }
        loops++;
        *p_last = index;
        actual_delay = buffer[index++];
    }

    if (status != VL53LB_ERROR_NONE) {
        vl53lb_write_gpio(p_dev, 2, 1);
    } else if (actual_delay != IR_END_OF_SEQUENCE) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        vl53lb_write_gpio(p_dev, 2, 1);
    }

    return status;
}

static vl53lb_error_t nvm_subset_read(vl53lb_configuration_t *p_dev, uint8_t *p_data, uint8_t start_addr,
                                      uint8_t words_to_read, uint16_t bytes_to_copy) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t nvm_addr;
    uint8_t nvm_data[4] = { 0 };
    uint8_t ib, words_read, nvm_ded;
    uint16_t bytes_read;

    _LOG_FUNCTION_START("");

    nvm_addr = start_addr;
    bytes_read = 0;
    words_read = 0;
    while ((status == VL53LB_ERROR_NONE) && (words_read < words_to_read)) {
        status = vl53lb_write8(p_dev, GO1_NVM_CTRL__ADDR, nvm_addr);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__GO, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_wait8_for(p_dev, GO1_NVM_CTRL__DONE, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read(p_dev, GO1_NVM_CTRL__DATAOUT, nvm_data, 4);
        }
        if (status == VL53LB_ERROR_NONE) {
            words_read++;
            status = vl53lb_read8(p_dev, GO1_NVM_CTRL__DED, &nvm_ded);
            if (status == VL53LB_ERROR_NONE) {
                if (nvm_ded == 0U) {
                    ib = 0;
                    while ((ib < 4U) && (bytes_read < bytes_to_copy)) {
                        *p_data++ = nvm_data[ib++];
                        bytes_read++;
                    }
                    nvm_addr += 1U;
                } else {
                    status = VL53LB_ERROR_NVM_CORRUPTED;
                }
            }
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__GO, 0x00);
        }
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_read_nvm_values(vl53lb_configuration_t *p_dev, uint8_t *p_data, uint8_t start_addr,
                                      uint16_t bytes_to_copy) {

    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint16_t nvm_words_asked;
    uint8_t words_to_read;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_data == NULL) || (bytes_to_copy == 0U) || (bytes_to_copy > (128U * 4U)) ||
        ((uint32_t)start_addr + (((uint32_t)bytes_to_copy + 3U) / 4U) > 128U)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT(
            "\nInvalid argument: p_dev or p_data is start_addr & bytes_to_copy combination is invalid\n\n");
    } else {
        nvm_words_asked = bytes_to_copy + 3U;
        nvm_words_asked /= 4U;
        words_to_read = (uint8_t)nvm_words_asked;
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_nvm_power_up(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__READ_WRITE, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = nvm_subset_read(p_dev, p_data, start_addr, words_to_read, bytes_to_copy);
            p_data += bytes_to_copy;
        }
        vl53lb_llutils_nvm_power_down(p_dev);
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_nvm_calibration(vl53lb_configuration_t *p_dev, uint8_t *p_data, uint16_t size) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_data == NULL) || (size < NVM_CALIB_SIZE)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev or p_data is NULL or size is smaller than NVM_CALIB_SIZE\n\n");
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_nvm_power_up(p_dev);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO1_NVM_CTRL__READ_WRITE, 0x01);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = nvm_subset_read(p_dev, p_data, 21U, NVM_WORDS_DEFECT_RTN_MPX_NB, NVM_BYTES_DEFECT_RTN_MPX_NB);
            p_data += NVM_BYTES_DEFECT_RTN_MPX_NB;
        }
        if (status == VL53LB_ERROR_NONE) {
            status = nvm_subset_read(p_dev, p_data, 35U, NVM_WORDS_CALIBRATION_NB, NVM_BYTES_CALIBRATION_NB);
            p_data += NVM_BYTES_CALIBRATION_NB;
        }
        vl53lb_llutils_nvm_power_down(p_dev);
        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_check_error(vl53lb_configuration_t *p_dev, uint8_t *p_status, uint8_t *p_has_error,
                                  uint8_t *p_error_code) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t data_status = 0;
    uint8_t has_error = 0;
    uint8_t error_code = 0;
    uint16_t LastAddress = 0;
    uint16_t dummy_to_read_end_addr;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_status == NULL) || (p_has_error == NULL) || (p_error_code == NULL)) {
        _LOG_TRACE_PRINT("\nInvalid argument: p_dev or p_status or p_has_error or p_error_code is NULL\n\n");
        return VL53LB_ERROR_INVALID_ARGUMENT;
    }

    status = vl53lb_read8(p_dev, GO1RSLRO_RNG_META_DATA__STATUS, &data_status);
    if (status == VL53LB_ERROR_NONE) {
        if ((data_status & 2U) == 2U) {
            has_error = 1;
            status = vl53lb_read8(p_dev, GO1RSLRO_RNG_META_DATA__ERROR_CODE, &error_code);
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_read16(p_dev, GO2HOST_UI__RESULT_END_ADDR, &LastAddress);
            }
            if (status == VL53LB_ERROR_NONE) {
                status = vl53lb_read16(p_dev, LastAddress, &dummy_to_read_end_addr);
            }
        }
    }

    *p_status = data_status;
    *p_has_error = has_error;
    *p_error_code = error_code;

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_set_detection_thresholds(vl53lb_configuration_t *p_dev, vl53lb_threshold_config_t *p_thresholds) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t mode;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_thresholds == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else if ((p_thresholds->threshold_distance_mode > VL53LB_NO_TARGET) ||
               (p_thresholds->threshold_pk_rate_mode > VL53LB_NO_TARGET)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else if ((p_thresholds->threshold_distance_lower > p_thresholds->threshold_distance_upper) ||
               (p_thresholds->threshold_pk_rate_lower > p_thresholds->threshold_pk_rate_upper)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else if ((p_thresholds->threshold_pk_rate_lower > MAX_PEAK_RATE_THRESHOLD) ||
               (p_thresholds->threshold_pk_rate_upper > MAX_PEAK_RATE_THRESHOLD)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        mode = (uint8_t)(p_thresholds->threshold_distance_mode) & 0x07U;
        mode |= ((uint8_t)(p_thresholds->threshold_pk_rate_mode) & 0x07U) << 3;
        mode |= (p_thresholds->threshold_no_distance & 0x01U) << 6;
        mode |= (p_thresholds->threshold_distance_select & 0x01U) << 7;

        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }

        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2CFG_NOTIFICATION__MODE, p_thresholds->notification_mode);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write8(p_dev, GO2CFG_THRESHOLD__MODE, mode);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write16(p_dev, GO2CFG_THRESHOLD__DISTANCE_UPPER, p_thresholds->threshold_distance_upper);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write16(p_dev, GO2CFG_THRESHOLD__DISTANCE_LOWER, p_thresholds->threshold_distance_lower);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write32(p_dev, GO2CFG_THRESHOLD__PK_RATE_UPPER,
                                    p_thresholds->threshold_pk_rate_upper & MAX_PEAK_RATE_THRESHOLD);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write32(p_dev, GO2CFG_THRESHOLD__PK_RATE_LOWER,
                                    p_thresholds->threshold_pk_rate_lower & MAX_PEAK_RATE_THRESHOLD);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_write16(p_dev, GO2CFG_THRESHOLD__SNR_CONFIDENCE_THRESHOLD,
                                    p_thresholds->threshold_snr_confidence_threshold);
        }

        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}

vl53lb_error_t vl53lb_get_detection_thresholds(vl53lb_configuration_t *p_dev, vl53lb_threshold_config_t *p_thresholds) {
    vl53lb_error_t status = VL53LB_ERROR_NONE;
    uint8_t mode = 0;
    uint32_t pk_rate = 0;

    _LOG_FUNCTION_START("");

    if ((p_dev == NULL) || (p_thresholds == NULL)) {
        status = VL53LB_ERROR_INVALID_ARGUMENT;
    } else {
        status = vl53lb_llutils_enter_host_accessmode(p_dev);
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_llutils_enable_fast_osc(p_dev);
        }

        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, GO2CFG_NOTIFICATION__MODE, &(p_thresholds->notification_mode));
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read8(p_dev, GO2CFG_THRESHOLD__MODE, &mode);
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read16(p_dev, GO2CFG_THRESHOLD__DISTANCE_UPPER, &(p_thresholds->threshold_distance_upper));
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read16(p_dev, GO2CFG_THRESHOLD__DISTANCE_LOWER, &(p_thresholds->threshold_distance_lower));
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read32(p_dev, GO2CFG_THRESHOLD__PK_RATE_UPPER, &pk_rate);
            p_thresholds->threshold_pk_rate_upper = pk_rate & MAX_PEAK_RATE_THRESHOLD;
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read32(p_dev, GO2CFG_THRESHOLD__PK_RATE_LOWER, &pk_rate);
            p_thresholds->threshold_pk_rate_lower = pk_rate & MAX_PEAK_RATE_THRESHOLD;
        }
        if (status == VL53LB_ERROR_NONE) {
            status = vl53lb_read16(p_dev, GO2CFG_THRESHOLD__SNR_CONFIDENCE_THRESHOLD,
                                   &(p_thresholds->threshold_snr_confidence_threshold));
        }
        if (status == VL53LB_ERROR_NONE) {
            p_thresholds->threshold_distance_mode = (mode & 0x07U);
            p_thresholds->threshold_pk_rate_mode = ((mode >> 3) & 0x07U);
            p_thresholds->threshold_no_distance = (mode >> 6) & 0x01U;
            p_thresholds->threshold_distance_select = (mode >> 7) & 0x01U;
        }

        vl53lb_llutils_disable_fast_osc(p_dev);
        vl53lb_llutils_exit_host_accessmode(p_dev);
    }

    _LOG_FUNCTION_END(status);

    return status;
}
