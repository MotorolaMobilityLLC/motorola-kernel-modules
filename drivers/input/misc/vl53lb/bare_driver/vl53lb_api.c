/**
 ******************************************************************************
 * @file    vl53lb_api.c
 * @brief   High-level API for the VL53LB Time-of-Flight sensor.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 ******************************************************************************
 */

#include "merge_pllldo_patch.h"
#include "vl53lb_api.h"
#include "vl53lb_config_mapper.h"
#include "vl53lb_hap_common_init.h"
#include "vl53lb_host_algo_processing_calibration.h"
#include "vl53lb_xc1_errors.h"

#define VL53LB_CAL_MAX_SAMPLES 102

/**
 * @brief Pre-defined configuration profile for continuous LONG distance
 *        mode at 30 Hz with ~28 ms integration time.
 *
 * This array contains a binary configuration block that is mapped
 * by the host algorithm processing layer and then written to the
 * device via @ref vl53lb_load_config().
 */
static uint8_t VL53LB_CFG_RNG_CONT_LONG_30HZ_28MS_DATA[] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x3F, 0x03, 0xFF, 0x01, 0x03, 0x00, 0x0F, 0x00, 0x00, 0x06, 0x01, 0x02, 0x58, 0x00,
	0x03, 0x00, 0x03, 0x01, 0x03, 0x01, 0x7F, 0x05, 0x00, 0x00, 0x1F, 0x7F, 0x1F, 0x00, 0x07,
	0x00, 0x18, 0x00, 0x10, 0x00, 0x13, 0x0B, 0x0F, 0x01, 0x20, 0x20, 0x00, 0x00, 0x64, 0x00,
	0x20, 0x00, 0x64, 0x00, 0x07, 0x03, 0x00, 0x02, 0x00, 0x04, 0x00, 0x04, 0x00, 0x04, 0x00,
	0x02, 0x05, 0x1E, 0x04, 0x1D, 0x05, 0x04, 0x00, 0x1F, 0x00, 0x17, 0x00, 0x10, 0x0C, 0x01,
	0xD6, 0x0F, 0x02, 0x00, 0x18, 0x00, 0x00, 0xF4, 0x00, 0x00, 0x00, 0x16, 0x01, 0x00, 0x00,
	0x0E, 0x20, 0x01, 0x07, 0x71, 0xEA, 0xFF, 0xE4, 0x6B, 0x11, 0xCC, 0x6A, 0x24, 0x00, 0x37,
	0xF9, 0x06, 0x04, 0x01, 0x1A, 0x0A, 0xFF, 0x00, 0x00, 0xE0, 0x01, 0x40, 0x01, 0x9A, 0x03,
	0x33, 0x00, 0xCD, 0x0C, 0xFF, 0x07, 0x00, 0x0C, 0x0A, 0x00, 0x02, 0x08, 0x0F, 0x05, 0x0D,
	0x07, 0x0C, 0x06, 0x0E, 0x04, 0x09, 0x03, 0x01, 0x0B, 0x01, 0x00, 0x20, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x01,
	0x00, 0x1E, 0x8C, 0x6E, 0x00, 0x00, 0x00, 0x01, 0x1F, 0x0A, 0x00, 0x7D, 0x00
};

/**
 * @brief Pre-defined configuration profile for continuous SHORT distance
 *        mode at 30 Hz with ~28 ms integration time.
 */
static uint8_t VL53LB_CFG_RNG_CONT_SHORT_30HZ_28MS_DATA[] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x3F, 0x03, 0xFF, 0x01, 0x03, 0x00, 0x0F, 0x00, 0x00, 0x2A, 0x00, 0x02, 0x58, 0x00,
	0x03, 0x00, 0x03, 0x01, 0x03, 0x01, 0x7F, 0x05, 0x00, 0x00, 0x1F, 0x7F, 0x1F, 0x00, 0x07,
	0x00, 0x18, 0x00, 0x10, 0x00, 0x13, 0x0B, 0x0F, 0x02, 0x20, 0x20, 0x00, 0x00, 0x64, 0x00,
	0x20, 0x00, 0x64, 0x00, 0x07, 0x03, 0x00, 0x02, 0x00, 0x04, 0x00, 0x04, 0x00, 0x04, 0x00,
	0x02, 0x05, 0x1E, 0x04, 0x1D, 0x05, 0x04, 0x00, 0x1F, 0x00, 0x17, 0x00, 0x10, 0x0C, 0x01,
	0xDF, 0x0F, 0x02, 0x00, 0x18, 0x00, 0x00, 0xE3, 0x00, 0x00, 0x00, 0xE3, 0x00, 0x00, 0x00,
	0x0E, 0x20, 0x01, 0x05, 0x71, 0xE4, 0xFF, 0xB8, 0x5E, 0x35, 0x45, 0x5E, 0x2E, 0x00, 0xB6,
	0xFA, 0x06, 0x04, 0x01, 0x1A, 0x0A, 0xFF, 0x00, 0x00, 0xE0, 0x01, 0x40, 0x01, 0x9A, 0x03,
	0x33, 0x00, 0xCD, 0x0C, 0xFF, 0x07, 0x00, 0x0C, 0x0A, 0x00, 0x02, 0x08, 0x0F, 0x05, 0x0D,
	0x07, 0x0C, 0x06, 0x0E, 0x04, 0x09, 0x03, 0x01, 0x0B, 0x01, 0x00, 0x20, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
	0x00, 0x1E, 0x8C, 0x6E, 0x00, 0x00, 0x00, 0x01, 0x1F, 0x0A, 0x00, 0xFA, 0x00
};

/**
 * @brief Pre-defined configuration profile for continuous MEDIUM distance
 *        mode at 30 Hz with ~28 ms integration time.
 */
static uint8_t VL53LB_CFG_RNG_CONT_MEDIUM_30HZ_28MS_DATA[] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x3F, 0x03, 0xFF, 0x01, 0x03, 0x00, 0x0F, 0x00, 0x00, 0x13, 0x00, 0x02, 0x58, 0x00,
	0x03, 0x00, 0x03, 0x01, 0x03, 0x01, 0x7F, 0x05, 0x00, 0x00, 0x1F, 0x7F, 0x1F, 0x00, 0x07,
	0x00, 0x18, 0x00, 0x10, 0x00, 0x13, 0x0B, 0x0F, 0x02, 0x20, 0x20, 0x00, 0x00, 0x64, 0x00,
	0x20, 0x00, 0x64, 0x00, 0x07, 0x03, 0x00, 0x02, 0x00, 0x04, 0x00, 0x04, 0x00, 0x04, 0x00,
	0x02, 0x05, 0x1E, 0x04, 0x1D, 0x05, 0x04, 0x00, 0x1F, 0x00, 0x17, 0x00, 0x10, 0x0C, 0x01,
	0xDB, 0x0F, 0x02, 0x00, 0x18, 0x00, 0x00, 0xF4, 0x00, 0x00, 0x00, 0x0A, 0x01, 0x00, 0x00,
	0x0E, 0x20, 0x01, 0x07, 0x73, 0xDD, 0xFF, 0xD1, 0x5B, 0x1F, 0x5B, 0x5B, 0x25, 0x00, 0x7E,
	0xFA, 0x06, 0x04, 0x01, 0x1A, 0x0A, 0xFF, 0x00, 0x00, 0xE0, 0x01, 0x40, 0x01, 0x9A, 0x03,
	0x33, 0x00, 0xCD, 0x0C, 0xFF, 0x07, 0x00, 0x0C, 0x0A, 0x00, 0x02, 0x08, 0x0F, 0x05, 0x0D,
	0x07, 0x0C, 0x06, 0x0E, 0x04, 0x09, 0x03, 0x01, 0x0B, 0x01, 0x00, 0x20, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x00, 0x1E, 0x8C, 0x6E, 0x00, 0x00, 0x00, 0x01, 0x1F, 0x0A, 0x00, 0x7D, 0x00
};

/**
 * @brief Pre-defined calibration configration for LONG distance
 *        mode at 30 Hz with ~28 ms integration time.
 */
static uint8_t VL53LB_CFG_CAL_XTALK_LONG_30HZ_28MS_DATA[] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x3F, 0x03, 0xFF, 0x01, 0x03, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x01, 0x02, 0x58, 0x00,
	0x03, 0x00, 0x03, 0x00, 0x03, 0x01, 0x7D, 0x07, 0x00, 0x00, 0x1F, 0x7F, 0x1F, 0x00, 0x00,
	0x00, 0x18, 0x00, 0x10, 0x00, 0x13, 0x0B, 0x0F, 0x01, 0x20, 0x20, 0x00, 0x00, 0x64, 0x00,
	0x20, 0x00, 0x64, 0x00, 0x07, 0x03, 0x00, 0x02, 0x00, 0x04, 0x00, 0x04, 0x00, 0x04, 0x00,
	0x02, 0x05, 0x1E, 0x04, 0x1D, 0x05, 0x04, 0x00, 0x1F, 0x00, 0x17, 0x00, 0x10, 0x0C, 0x00,
	0xD6, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x08, 0x04, 0x01, 0x1A, 0x0A, 0xFF, 0x00, 0x00, 0xE0, 0x01, 0x40, 0x01, 0x9A, 0x03,
	0x33, 0x00, 0xCD, 0x0C, 0xFF, 0x07, 0x00, 0x0C, 0x0A, 0x00, 0x02, 0x08, 0x0F, 0x05, 0x0D,
	0x07, 0x0C, 0x06, 0x0E, 0x04, 0x09, 0x03, 0x01, 0x0B, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x01,
	0x00, 0x1E, 0x8C, 0x6E, 0x00, 0x00, 0x00, 0x01, 0x1F, 0x0A, 0x00, 0x7D, 0x00
};

/**
 * @brief Pre-defined calibration configration for SHORT distance
 *        mode at 30 Hz with ~28 ms integration time.
 */
static uint8_t VL53LB_CFG_CAL_XTALK_SHORT_30HZ_28MS_DATA[] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x3F, 0x03, 0xFF, 0x01, 0x03, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x02, 0x58, 0x00,
	0x03, 0x00, 0x03, 0x00, 0x03, 0x01, 0x7D, 0x07, 0x00, 0x00, 0x1F, 0x7F, 0x1F, 0x00, 0x00,
	0x00, 0x18, 0x00, 0x10, 0x00, 0x13, 0x0B, 0x0F, 0x02, 0x20, 0x20, 0x00, 0x00, 0x64, 0x00,
	0x20, 0x00, 0x64, 0x00, 0x07, 0x03, 0x00, 0x02, 0x00, 0x04, 0x00, 0x04, 0x00, 0x04, 0x00,
	0x02, 0x05, 0x1E, 0x04, 0x1D, 0x05, 0x04, 0x00, 0x1F, 0x00, 0x17, 0x00, 0x10, 0x0C, 0x00,
	0xDF, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x08, 0x04, 0x01, 0x1A, 0x0A, 0xFF, 0x00, 0x00, 0xE0, 0x01, 0x40, 0x01, 0x9A, 0x03,
	0x33, 0x00, 0xCD, 0x0C, 0xFF, 0x07, 0x00, 0x0C, 0x0A, 0x00, 0x02, 0x08, 0x0F, 0x05, 0x0D,
	0x07, 0x0C, 0x06, 0x0E, 0x04, 0x09, 0x03, 0x01, 0x0B, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
	0x00, 0x1E, 0x8C, 0x6E, 0x00, 0x00, 0x00, 0x01, 0x1F, 0x0A, 0x00, 0xFA, 0x00
};

/**
 * @brief Pre-defined calibration configration for MEDIUM distance
 *        mode at 30 Hz with ~28 ms integration time.
 */
static uint8_t VL53LB_CFG_CAL_XTALK_MEDIUM_30HZ_28MS_DATA[] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x3F, 0x03, 0xFF, 0x01, 0x03, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x02, 0x58, 0x00,
	0x03, 0x00, 0x03, 0x00, 0x03, 0x01, 0x7D, 0x07, 0x00, 0x00, 0x1F, 0x7F, 0x1F, 0x00, 0x00,
	0x00, 0x18, 0x00, 0x10, 0x00, 0x13, 0x0B, 0x0F, 0x02, 0x20, 0x20, 0x00, 0x00, 0x64, 0x00,
	0x20, 0x00, 0x64, 0x00, 0x07, 0x03, 0x00, 0x02, 0x00, 0x04, 0x00, 0x04, 0x00, 0x04, 0x00,
	0x02, 0x05, 0x1E, 0x04, 0x1D, 0x05, 0x04, 0x00, 0x1F, 0x00, 0x17, 0x00, 0x10, 0x0C, 0x00,
	0xDB, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x08, 0x04, 0x01, 0x1A, 0x0A, 0xFF, 0x00, 0x00, 0xE0, 0x01, 0x40, 0x01, 0x9A, 0x03,
	0x33, 0x00, 0xCD, 0x0C, 0xFF, 0x07, 0x00, 0x0C, 0x0A, 0x00, 0x02, 0x08, 0x0F, 0x05, 0x0D,
	0x07, 0x0C, 0x06, 0x0E, 0x04, 0x09, 0x03, 0x01, 0x0B, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x00, 0x1E, 0x8C, 0x6E, 0x00, 0x00, 0x00, 0x01, 0x1F, 0x0A, 0x00, 0x7D, 0x00
};

/**
 * @brief Base address for patch data.
 *
 * The corresponding data block is written starting at this address
 * via @ref vl53lb_load_fw_patch().
 */
#define VL53LB_PATCH_DATA_ADDR VL53LB_GO1_MERGE_PLLLDO_PATCH_DATA_ADDR

/**
 * @brief patch data block.
 */
static uint8_t VL53LB_PATCH_DATA[] = VL53LB_GO1_MERGE_PLLLDO_PATCH_DATA;

/**
 * @brief Base address for patch code.
 *
 * The corresponding code block is written starting at this address
 * via @ref vl53lb_load_fw_patch().
 */
#define VL53LB_PATCH_CODE_ADDR VL53LB_GO1_MERGE_PLLLDO_PATCH_CODE_ADDR

/**
 * @brief GO1 IRC merge algorithm patch code block.
 */
static uint8_t VL53LB_PATCH_CODE[] = VL53LB_GO1_MERGE_PLLLDO_PATCH_CODE;

/**
 * @brief Base address for GO2 bug-fix patch data.
 *
 * The corresponding data block is written starting at this address
 * via @ref vl53lb_load_fw_patch().
 */
#define VL53LB_GO2_BUG_FIXES_PATCH_DATA_ADDR 0x0060

/**
 * @brief GO2 bug-fix patch data block.
 *
 * This table contains patch data that fixes known issues in
 * autonomous ranging mode.
 */
static uint8_t VL53LB_GO2_BUG_FIXES_PATCH_DATA[] = { 0x01, 0x07, 0x06, 0x00, 0x00, 0xB8, 0x27, 0xE8,
						     0x27, 0x00, 0x00, 0x00, 0x00, 0xDC, 0x13, 0x40,
						     0x15, 0x4A, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00,
						     0x01, 0xDF, 0x00, 0x80, 0x01, 0xB7, 0x09, 0x00,
						     0x01, 0x9B, 0x00, 0x04, 0x00 };

/**
 * @brief Encode an 8-bit error with source line information.
 *
 * Error format:
 * - bit31      : 0
 * - bit30..16  : error information, currently 8-bit error code stored in bit23..16
 * - bit15..0   : source line number
 *
 * @param err   8-bit error code.
 * @param line  Source line number.
 *
 * @return Encoded VL53LB_Error value.
 */
static inline VL53LB_Error vl53lb_error_encode(uint8_t err, uint16_t line)
{
	return (VL53LB_Error)((((uint32_t)err & 0xFFU) << 16) | ((uint32_t)line & 0xFFFFU));
}

#define VL53LB_ERROR(err) vl53lb_error_encode((uint8_t)err, (uint16_t)__LINE__)

/**
 * @brief Swap the byte order of a 32-bit value.
 *
 * @param val  32-bit value to swap.
 *
 * @return  Byte-swapped 32-bit value.
 */
static inline uint32_t vl53lb_swab32(uint32_t val)
{
	return ((val & 0x000000FFU) << 24) | ((val & 0x0000FF00U) << 8) |
	       ((val & 0x00FF0000U) >> 8) | ((val & 0xFF000000U) >> 24);
}

/**
 * @brief Initialize the VL53LB sensor and host algorithm structures.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_SensorInit(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	if (!dev->is_nvm_cal)
		return VL53LB_ERROR(VL53LB_ERROR_NVM_CORRUPTED);

	/* Initialize core driver. */
	ret = vl53lb_init(&dev->core_dev, &dev->init_param);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);

	/* Initialize HAP. */
	ret = vl53lb_host_algo_processing_init(&dev->hap_dev, &dev->results);
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	/* Map NVM calibration data into HAP structures. */
	ret = vl53lb_host_algo_processing_nvm_calibration_mapper(
		&dev->hap_dev, (uint8_t *)&dev->nvm_cal, sizeof(dev->nvm_cal));
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	/* Reset range config. */
	dev->range_config.range_mode = VL53LB_RANGING_MODE_INVALID;
	dev->range_config.distance_mode = VL53LB_DISTANCE_MODE_INVALID;
	dev->range_config.range_rate_hz = 0;
	dev->range_config.integration_time_us = 0;
	return ret;
}

/**
 * @brief Start ranging on the VL53LB sensor.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_StartRanging(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;
	int32_t distance_mode;

	if (dev == NULL || dev->range_config.distance_mode > VL53LB_DISTANCE_MODE__LONG)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);

	distance_mode = dev->range_config.distance_mode;
	if (dev->has_adaptive[distance_mode])
		ret = vl53lb_host_algo_processing_adaptive_decode(
			&dev->hap_dev, dev->adaptive_buf[distance_mode],
			VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE);
	else
		ret = vl53lb_host_algo_processing_calibration_adaptive(
			&dev->hap_dev, dev->adaptive_buf[distance_mode],
			VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE);
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	ret = vl53lb_start_ranging(&dev->core_dev);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	if (dev->psample_ring)
		memset(dev->psample_ring, 0, sizeof(struct vl53lb_debug_sample_ring));
	return VL53LB_ERR_NONE;
}

/**
 * @brief Stop ongoing ranging on the VL53LB sensor.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_StopRanging(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;
	int32_t distance_mode;

	if (dev == NULL || dev->range_config.distance_mode > VL53LB_DISTANCE_MODE__LONG)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_stop_ranging(&dev->core_dev);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);

	distance_mode = dev->range_config.distance_mode;
	ret = vl53lb_host_algo_processing_adaptive_encode(&dev->hap_dev,
							  dev->adaptive_buf[distance_mode],
							  VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE);
	if (ret == VL53LB_HAP_NO_ERR)
		dev->has_adaptive[distance_mode] = 1;
	return ret;
}

/**
 * @brief Check if new ranging data is ready.
 *
 * @param dev             Pointer to device instance.
 * @param p_is_data_ready Pointer to location where the ready flag
 *                        will be stored (1 = ready, 0 = not ready).
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_CheckForDataReady(struct VL53LB_Dev *dev, uint8_t *p_is_data_ready)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL || p_is_data_ready == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_check_data_ready(&dev->core_dev, p_is_data_ready);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	return VL53LB_ERR_NONE;
}

/**
 * @brief Query runtime error status from the VL53LB sensor.
 *
 * This function reads the device error registers and maps low-level
 * error information to a simplified driver-level status for callers.
 *
 * @param dev    Pointer to device instance.
 * @param error  Pointer to output error status.
 *
 * @return
 *  - VL53LB_ERR_NONE when the query succeeds.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_CheckError(struct VL53LB_Dev *dev, uint8_t *error)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;
	uint8_t status, has_error, error_code;

	if (dev == NULL || error == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_check_error(&dev->core_dev, &status, &has_error, &error_code);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	if (has_error) {
		if (error_code == VL53LB_LS_ERROR_CONTINUITY_FAIL)
			*error = VL53LB_ERROR_RESTART_RANGE;
		else
			*error = error_code;
	} else
		*error = VL53LB_ERROR_NONE;
	return VL53LB_ERR_NONE;
}

/**
 * @brief Configure the ranging mode, distance mode and timing for the
 * VL53LB sensor.
 *
 * @param dev           Pointer to device instance.
 * @param range_config  Pointer to desired range configuration structure.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_SetRangeConfig(struct VL53LB_Dev *dev, struct vl53lb_range_config *range_config)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;
	struct vl53lb_host_algo_processing_timing_dev timing = { 0 };
	uint8_t start_stop_gpio_not_reg;

	if (dev == NULL || range_config == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);

	/* Only support Continous and Autonomous mode */
	if (range_config->range_mode != VL53LB_RANGING_MODE_CONTINUOUS &&
	    range_config->range_mode != VL53LB_RANGING_MODE_AUTONOMOUS)
		return VL53LB_ERROR(VL53LB_ERROR_NOT_IMPLEMENTED);

	/* Load FW patch if range mode has changed. */
	if (range_config->range_mode != dev->range_config.range_mode) {
		start_stop_gpio_not_reg = dev->init_param.start_stop_use_gpio_not_reg;
		if (range_config->range_mode == VL53LB_RANGING_MODE_CONTINUOUS) {
			ret = vl53lb_load_fw_patch(&dev->core_dev, VL53LB_PATCH_DATA_ADDR,
						   VL53LB_PATCH_DATA, sizeof(VL53LB_PATCH_DATA));
			if (ret != VL53LB_ERROR_NONE)
				return VL53LB_ERROR(ret);

			ret = vl53lb_load_fw_patch(&dev->core_dev, VL53LB_PATCH_CODE_ADDR,
						   VL53LB_PATCH_CODE, sizeof(VL53LB_PATCH_CODE));
			if (ret != VL53LB_ERROR_NONE)
				return VL53LB_ERROR(ret);

		} else { /* VL53LB_RANGING_MODE_AUTONOMOUS */
			ret = vl53lb_load_fw_patch(&dev->core_dev,
						   VL53LB_GO2_BUG_FIXES_PATCH_DATA_ADDR,
						   VL53LB_GO2_BUG_FIXES_PATCH_DATA,
						   sizeof(VL53LB_GO2_BUG_FIXES_PATCH_DATA));
			if (ret != VL53LB_ERROR_NONE)
				return VL53LB_ERROR(ret);

			/* Use gpio2 for autonomous mode. */
			start_stop_gpio_not_reg = 1;
		}

		ret = vl53lb_set_ranging_mode(&dev->core_dev, range_config->range_mode,
					      start_stop_gpio_not_reg);
		if (ret != VL53LB_ERROR_NONE)
			return VL53LB_ERROR(ret);
	}

	/* Load configure if range configure has changed */
	if (range_config->distance_mode != dev->range_config.distance_mode ||
	    range_config->range_rate_hz != dev->range_config.range_rate_hz ||
	    range_config->integration_time_us != dev->range_config.integration_time_us) {

		/* Select configuration table by distance mode. */
		if (range_config->is_cal) {
			if (range_config->distance_mode == VL53LB_DISTANCE_MODE__LONG)
				memcpy(dev->config_data, VL53LB_CFG_CAL_XTALK_LONG_30HZ_28MS_DATA,
				       sizeof(dev->config_data));
			else if (range_config->distance_mode == VL53LB_DISTANCE_MODE__SHORT)
				memcpy(dev->config_data, VL53LB_CFG_CAL_XTALK_SHORT_30HZ_28MS_DATA,
				       sizeof(dev->config_data));
			else if (range_config->distance_mode == VL53LB_DISTANCE_MODE__MEDIUM)
				memcpy(dev->config_data, VL53LB_CFG_CAL_XTALK_MEDIUM_30HZ_28MS_DATA,
				       sizeof(dev->config_data));
			else
				return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
		} else {
			if (range_config->distance_mode == VL53LB_DISTANCE_MODE__LONG)
				memcpy(dev->config_data, VL53LB_CFG_RNG_CONT_LONG_30HZ_28MS_DATA,
				       sizeof(dev->config_data));
			else if (range_config->distance_mode == VL53LB_DISTANCE_MODE__SHORT)
				memcpy(dev->config_data, VL53LB_CFG_RNG_CONT_SHORT_30HZ_28MS_DATA,
				       sizeof(dev->config_data));
			else if (range_config->distance_mode == VL53LB_DISTANCE_MODE__MEDIUM)
				memcpy(dev->config_data, VL53LB_CFG_RNG_CONT_MEDIUM_30HZ_28MS_DATA,
				       sizeof(dev->config_data));
			else
				return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
		}

		/* Map raw configuration into HAP structures. */
		ret = vl53lb_host_algo_processing_config_mapper(&dev->hap_dev, dev->config_data,
								sizeof(dev->config_data));
		if (ret != VL53LB_HAP_NO_ERR)
			return ret;

		/* Apply crosstalk compensation if available for this distance mode. */
		if (dev->is_xtalk[range_config->distance_mode]) {
			ret = vl53lb_host_algo_processing_config_xtalk(
				&dev->hap_dev, dev->xtalk_data[range_config->distance_mode],
				VL53LB_DEF__XC1_CAL_DATA_BUF_SZ);
			if (ret != VL53LB_HAP_NO_ERR)
				return ret;
		}

		/* Update timing in HAP. */
		timing.ranging_rate = range_config->range_rate_hz;
		timing.integration_time = range_config->integration_time_us;
		ret = vl53lb_host_algo_processing_timing(&dev->hap_dev, &timing);
		if (ret != VL53LB_HAP_NO_ERR)
			return ret;

		/* Encode configuration back to binary format for the core driver. */
		ret = vl53lb_host_algo_processing_config_encode(&dev->hap_dev, dev->config_data,
								sizeof(dev->config_data));
		if (ret != VL53LB_HAP_NO_ERR)
			return ret;

		/* Load configuration into the device. */
		ret = vl53lb_load_config(&dev->core_dev, dev->config_data,
					 sizeof(dev->config_data));
		if (ret != VL53LB_ERROR_NONE)
			return VL53LB_ERROR(ret);

		/* reset threshold */
		memset(&dev->thresholds, 0, sizeof(dev->thresholds));
	}

	/* Cache current configuration in device context. */
	dev->range_config = *range_config;
	return VL53LB_ERR_NONE;
}

/**
 * @brief Helper to dump raw ranging data into the debug sample ring buffer.
 *
 * @param psample_ring Pointer to the debug sample ring buffer.
 * @param raw_data     Pointer to the raw ranging data packet.
 * @param raw_size     Size of the raw data packet.
 * @param stream_count Current stream count from the ranging metadata.
 *
 * @return void
 */
static inline void vl53lb_dump_data_frame(struct vl53lb_debug_sample_ring *psample_ring,
					  vl53lb_range_packet_t *raw_data, uint16_t raw_size,
					  uint8_t stream_count)
{
	uint8_t index = psample_ring->write_pos;

	psample_ring->sample[index].sample_number = psample_ring->sample_count;
	psample_ring->sample[index].raw_data = *raw_data;
	psample_ring->sample[index].raw_size = raw_size;
	psample_ring->sample[index].stream_count = stream_count;
	psample_ring->sample_count++;
	psample_ring->write_pos = (psample_ring->write_pos + 1) % VL53LB_SAMPLE_NUM;
	if (psample_ring->write_pos == psample_ring->read_pos)
		psample_ring->read_pos = (psample_ring->read_pos + 1) % VL53LB_SAMPLE_NUM;
}

/**
 * @brief Retrieve and process a single ranging result.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_GetResult(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;
	uint16_t raw_size;

	if (dev == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	memset(&dev->raw_data, 0, sizeof(dev->raw_data));
	ret = vl53lb_get_range_packet(&dev->core_dev, &dev->raw_data, &raw_size);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	if (raw_size > sizeof(dev->raw_data))
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	if (dev->is_print_raw_data)
		vl53lb_print_raw_data(&dev->core_dev, (uint8_t *)&dev->raw_data, raw_size);

	ret = vl53lb_host_algo_processing(&dev->hap_dev, &dev->results, (uint8_t *)&dev->raw_data,
					  raw_size);
	if (dev->psample_ring)
		vl53lb_dump_data_frame(dev->psample_ring, &dev->raw_data, raw_size,
				       dev->results.meta.stream_count);
	return ret;
}

/**
 * @brief Configure detection thresholds for the VL53LB sensor.
 *
 * @param dev          Pointer to device instance.
 * @param p_thresholds Pointer to threshold configuration structure.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_SetDetectionThresholds(struct VL53LB_Dev *dev,
					   vl53lb_threshold_config_t *p_thresholds)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL || p_thresholds == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	if (p_thresholds->notification_mode == dev->thresholds.notification_mode &&
	    p_thresholds->threshold_distance_mode == dev->thresholds.threshold_distance_mode &&
	    p_thresholds->threshold_pk_rate_mode == dev->thresholds.threshold_pk_rate_mode &&
	    p_thresholds->threshold_distance_select == dev->thresholds.threshold_distance_select &&
	    p_thresholds->threshold_no_distance == dev->thresholds.threshold_no_distance &&
	    p_thresholds->threshold_distance_upper == dev->thresholds.threshold_distance_upper &&
	    p_thresholds->threshold_distance_lower == dev->thresholds.threshold_distance_lower &&
	    p_thresholds->threshold_pk_rate_upper == dev->thresholds.threshold_pk_rate_upper &&
	    p_thresholds->threshold_pk_rate_lower == dev->thresholds.threshold_pk_rate_lower &&
	    p_thresholds->threshold_snr_confidence_threshold ==
		    dev->thresholds.threshold_snr_confidence_threshold)
		return VL53LB_ERR_NONE;
	ret = vl53lb_set_detection_thresholds(&dev->core_dev, p_thresholds);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	dev->thresholds = *p_thresholds;
	return VL53LB_ERR_NONE;
}

/**
 * @brief Read detection thresholds from the VL53LB sensor.
 *
 * @param dev          Pointer to device instance.
 * @param p_thresholds Pointer to structure where thresholds will be stored.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_GetDetectionThresholds(struct VL53LB_Dev *dev,
					   vl53lb_threshold_config_t *p_thresholds)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL || p_thresholds == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_get_detection_thresholds(&dev->core_dev, p_thresholds);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	return VL53LB_ERR_NONE;
}

/**
 * @brief Read and cache NVM calibration data from the device.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_ReadNVMCali(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_get_nvm_calibration(&dev->core_dev, (uint8_t *)&dev->nvm_cal,
					 sizeof(dev->nvm_cal));
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	dev->is_nvm_cal = 1;
	return VL53LB_ERR_NONE;
}

/**
 * @brief Get the unique identifier (UID) of the sensor.
 *
 * @param dev          Pointer to device instance.
 * @param p_sensor_uid Pointer to a 64-bit variable that will receive
 *                          the sensor UID. Must not be NULL.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_GetUID(struct VL53LB_Dev *dev, uint64_t *p_sensor_uid)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL || p_sensor_uid == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_get_sensor_uid(&dev->core_dev, p_sensor_uid);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	return VL53LB_ERR_NONE;
}

/**
 * @brief Get the sensor test program FMT version.
 *
 * @param dev            Pointer to device instance.
 * @param p_test_version Pointer to a 32-bit variable that will receive
 *                       the test version. Must not be NULL.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_GetTestVersion(struct VL53LB_Dev *dev, uint32_t *p_test_version)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;
	uint32_t test_version;

	if (dev == NULL || p_test_version == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	ret = vl53lb_get_test_version(&dev->core_dev, &test_version);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);

	*p_test_version = vl53lb_swab32(test_version);
	return VL53LB_ERR_NONE;
}

/**
 * @brief  Perform crosstalk calibration for the VL53LB sensor.
 *
 * This function runs the on‑target crosstalk calibration sequence using a
 * flat target placed at a known distance in front of the sensor.
 * The result is used internally by the ranging algorithm to compensate
 * for optical crosstalk.
 *
 * @param dev                  Pointer to device instance.
 * @param distance_mode        Distance mode to be used during calibration:
 *                             - VL53LB_DISTANCE_MODE__SHORT
 *                             - VL53LB_DISTANCE_MODE__MEDIUM
 *                             - VL53LB_DISTANCE_MODE__LONG
 * @param char_buf             Pointer to buffer where full crosstalk
 *                             characterization data will be encoded.
 *                             The buffer size must be at least
 *                             VL53LB_DEF__XC1_CHAR_DATA_BUF_SZ bytes.
 *                             If NULL, characterization data encoding is skipped.
 * @param buff_size            Size of the characterization buffer pointed to
 *                             by @p char_buf. Must be at least
 *                             VL53LB_DEF__XC1_CHAR_DATA_BUF_SZ bytes when
 *                             @p char_buf is non-NULL.
 *
 * @return VL53LB_Error        VL53LB_ERROR_NONE on success or an error code
 *                             indicating the failure reason.
 */
VL53LB_Error VL53LB_CalibrateXtalk(struct VL53LB_Dev *dev, uint8_t distance_mode, uint8_t *char_buf,
				   uint32_t buff_size)
{
	VL53LB_Error ret;
	vl53lb_error_t stop_ret;
	uint8_t value, index;
	uint16_t raw_size;
	struct vl53lb_range_config range_config = { VL53LB_RANGING_MODE_CONTINUOUS, distance_mode,
						    30, 28300, 1 };

	/* Validate calibration arguments. */
	if (dev == NULL || distance_mode > VL53LB_DISTANCE_MODE__LONG)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);

	/* Initialize sensor and HAP before calibration. */
	ret = VL53LB_SensorInit(dev);
	if (ret != VL53LB_ERR_NONE)
		return ret;

	ret = vl53lb_host_algo_processing_calibration_init(&dev->hap_dev, &dev->cal);
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	/* Map NVM calibration data into HAP structures. */
	ret = vl53lb_host_algo_processing_nvm_calibration_mapper(
		&dev->hap_dev, (uint8_t *)&dev->nvm_cal, NVM_CALIB_SIZE);
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	/* Disable existing xtalk during calibration. */
	dev->is_xtalk[distance_mode] = 0;

	/* Apply 28.3ms@30hz range configuration. */
	ret = VL53LB_SetRangeConfig(dev, &range_config);
	if (ret != VL53LB_ERR_NONE)
		return ret;

	/* These values are set to these default values in
	 * vl53lb_host_algo_processing_calibration_init but can be tuned by the user for better
	 * performance depending on the use case and environment
	 */
	dev->cal.rate_fractional_bits = 14U;
	dev->cal.rate_scaler = 6144U;
	dev->cal.rate_margin_mcps_per_spad = 0U;
	dev->cal.rate_max_mcps_per_spad = 4096U;
	dev->cal.rate_min_mcps_per_spad = 163U;
	dev->cal.min_valid_cal_samples = 32U;
	dev->cal.min_valid_mon_samples = 16U;

	/* set the calibration configuration */
	ret = vl53lb_host_algo_processing_calibration_config(&dev->hap_dev, &dev->cal);
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	/* Start continuous ranging. */
	ret = vl53lb_start_ranging(&dev->core_dev);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	if (dev->psample_ring)
		memset(dev->psample_ring, 0, sizeof(struct vl53lb_debug_sample_ring));

	/* Main loop: collect and process range data. */
	do {
		/* Wait for data ready with timeout. */
		for (index = 0; index < 200; index++) {
			vl53lb_wait_ms(NULL, 1);
			ret = vl53lb_check_data_ready(&dev->core_dev, &value);
			if (ret != VL53LB_ERROR_NONE) {
				ret = VL53LB_ERROR(ret);
				goto FAIL_XTALK;
			}
			if (value == 1)
				break;
		}
		if (index >= 200) {
			ret = VL53LB_ERROR(VL53LB_ERROR_TIMEOUT);
			goto FAIL_XTALK;
		}

		/* Read histogram and range buffer. */
		memset(&dev->raw_data, 0, sizeof(dev->raw_data));
		ret = vl53lb_get_range_packet(&dev->core_dev, &dev->raw_data, &raw_size);
		if (ret != VL53LB_ERROR_NONE) {
			ret = VL53LB_ERROR(ret);
			goto FAIL_XTALK;
		}

		/* Process calibration with HAP*/
		ret = vl53lb_host_algo_processing_calibration(&dev->hap_dev, &dev->cal,
							      (uint8_t *)&dev->raw_data, raw_size);
		if (dev->psample_ring)
			vl53lb_dump_data_frame(dev->psample_ring, &dev->raw_data, raw_size,
					       dev->cal.cal_data.status.call_count);
		if (ret != VL53LB_HAP_NO_ERR)
			goto FAIL_XTALK;
	} while (dev->cal.cal_data.status.call_count < VL53LB_CAL_MAX_SAMPLES);

	/* Stop ranging after calibration completes. */
	ret = vl53lb_stop_ranging(&dev->core_dev);
	if (ret != VL53LB_ERROR_NONE) {
		ret = VL53LB_ERROR(ret);
		return ret;
	}

	/* Encode the part to part shape and rate data from the calibration structures into a
	 * buffer
	 */
	ret = vl53lb_host_algo_processing_calibration_encode(&dev->hap_dev, &dev->cal,
							     dev->xtalk_data[distance_mode],
							     VL53LB_DEF__XC1_CAL_DATA_BUF_SZ);
	if (ret != VL53LB_HAP_NO_ERR)
		return ret;

	/* Calculate the xtalk value (cps per spad). */
	dev->xtalk_value[distance_mode] =
		(uint32_t)((dev->hap_dev.input.cfg.xtalk_rate.mcps_per_spad_default * 1000000ULL) >>
			   dev->hap_dev.input.cfg.xtalk_rate.mcps_frac_bits);

	if (char_buf != NULL) {
		/* Encode the full xtalk characterization data into a buffer */
		ret = vl53lb_host_algo_processing_characterization_encode(&dev->hap_dev, &dev->cal,
									  char_buf, buff_size);
		if (ret != VL53LB_HAP_NO_ERR)
			return ret;
	}
	dev->is_xtalk[distance_mode] = 1;
	dev->range_config.distance_mode = VL53LB_DISTANCE_MODE_INVALID;
	return VL53LB_ERR_NONE;

FAIL_XTALK:
	/* Ensure ranging is stopped in case of calibration failure.
	 * Preserve the original error in ret even if stop also fails.
	 */
	stop_ret = vl53lb_stop_ranging(&dev->core_dev);
	if (stop_ret != VL53LB_ERROR_NONE)
		/* Intentionally ignored: cleanup failure must not hide original error. */
		(void)stop_ret;
	return ret;
}

/**
 * @brief  Decode VL53LB crosstalk data from user buffers into driver state.
 *
 * This helper function restores the internal crosstalk calibration
 * and characterization data in @p dev->cal.cal_data from optional input
 * buffers provided by the caller.
 *
 * - If @p cal_buf is not NULL, the function decodes the RATE_AND_SHAPE
 *   crosstalk calibration data from @p cal_buf.
 * - If @p char_buf is not NULL, the function decodes all available
 *   crosstalk characterization data from @p char_buf.
 *
 * This allows an application to reload previously stored calibration
 * data and skip the full crosstalk calibration sequence.
 *
 * @param dev       Pointer to device instance.
 * @param cal_buf   Pointer to buffer containing RATE_AND_SHAPE crosstalk
 *                  calibration data.
 *                  The buffer size must be at least
 *                  VL53LB_DEF__XC1_CAL_DATA_BUF_SZ bytes.
 *                  If NULL, calibration data decoding is skipped.
 * @param char_buf  Pointer to buffer containing full crosstalk
 *                  characterization data.
 *                  The buffer size must be at least
 *                  VL53LB_DEF__XC1_CHAR_DATA_BUF_SZ bytes.
 *                  If NULL, characterization data decoding is skipped.
 *
 * @return VL53LB_Error
 *         - VL53LB_ERR_NONE on success.
 *         - A non-zero error code returned by
 *           vl53lb_xc1_cal_data_decode_buffer() or
 *           vl53lb_xc1_char_data_decode_buffer() if decoding fails.
 */
VL53LB_Error VL53LB_DecodeXtalkBuf(struct VL53LB_Dev *dev, uint8_t *cal_buf, uint8_t *char_buf)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);
	if (cal_buf) {
		ret = vl53lb_xc1_cal_data_decode_buffer(VL53LB_XTALK_BUFFER_DATA_EN__RATE_AND_SHAPE,
							cal_buf, VL53LB_DEF__XC1_CAL_DATA_BUF_SZ,
							&dev->cal.cal_data);
		if (ret != VL53LB_XC1_NO_ERROR)
			return ret;
	}
	if (char_buf) {
		ret = vl53lb_xc1_char_data_decode_buffer(VL53LB_XTALK_BUFFER_DATA_EN__ALL, char_buf,
							 VL53LB_DEF__XC1_CHAR_DATA_BUF_SZ,
							 &dev->cal.cal_data);
	}
	return ret;
}

/**
 * @brief Put the VL53LB sensor into GO2 retention mode.
 *
 * This function switches the device into retention mode through the
 * low-level utility layer. Retention mode preserves part of the device
 * state while reducing power consumption compared with normal active mode.
 *
 * After entering retention, the cached @ref range_config.range_mode is
 * invalidated so that the patch will be re-applied after exiting retention.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_EnterRetention(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);

	ret = vl53lb_llutils_enter_go2_retention(&dev->core_dev);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);

	dev->range_config.range_mode = VL53LB_RANGING_MODE_INVALID;
	return VL53LB_ERR_NONE;
}

/**
 * @brief Bring the VL53LB sensor out of GO2 retention mode.
 *
 * This function restores device accessibility after retention mode by
 * calling the low-level retention-exit helper.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Encoded low-level/core error returned by @ref VL53LB_ERROR() on device access failure.
 *  - Original HAP/XC1 error code returned as-is on host algorithm failure.
 *
 * Error source can be identified by the top bit of the returned value.
 */
VL53LB_Error VL53LB_ExitRetention(struct VL53LB_Dev *dev)
{
	VL53LB_Error ret = VL53LB_ERR_NONE;

	if (dev == NULL)
		return VL53LB_ERROR(VL53LB_ERROR_INVALID_ARGUMENT);

	ret = vl53lb_llutils_exit_go2_rentention(&dev->core_dev);
	if (ret != VL53LB_ERROR_NONE)
		return VL53LB_ERROR(ret);
	return VL53LB_ERR_NONE;
}
