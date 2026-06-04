/* SPDX-License-Identifier: GPL-2.0-only OR BSD-3-Clause */
/**
 ******************************************************************************
 * @file    vl53lb_api.h
 * @brief   High-level API for the VL53LB Time-of-Flight sensor.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 ******************************************************************************
 */

#ifndef VL53LB_DRV_API_H_
#define VL53LB_DRV_API_H_

#include "vl53lb_core.h"
#include "vl53lb_hap_common_errors.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_host_algo_processing.h"
#include "vl53lb_llutils.h"
#include "vl53lb_xc1_luts.h"
#include "vl53lb_xtalk_cal_gen1.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VL53LB_RANGING_MODE_INVALID ((uint8_t)255U)
#define VL53LB_DISTANCE_MODE_INVALID ((uint8_t)255U)

struct vl53lb_range_config {
	uint8_t range_mode;
	uint8_t distance_mode;
	uint16_t range_rate_hz;
	uint32_t integration_time_us;
	uint8_t is_cal;
};

struct VL53LB_Dev {
	vl53lb_init_param_t init_param;
	vl53lb_configuration_t core_dev;
	vl53lb_nvm_calibration_t nvm_cal;
	struct vl53lb_host_algo_processing_dev hap_dev;
	struct vl53lb_host_algo_processing_calibration_data cal;
	uint8_t is_nvm_cal;
	uint8_t is_xtalk[3];
	uint8_t xtalk_data[3][VL53LB_DEF__XC1_CAL_DATA_BUF_SZ];
	uint32_t xtalk_value[3];
	struct vl53lb_range_config range_config;
	vl53lb_threshold_config_t thresholds;
	struct vl53lb_results_data results;
};

typedef int32_t VL53LB_Error;
#define VL53LB_ERR_NONE ((VL53LB_Error)0)

/**
 * @brief Initialize the VL53LB sensor and host algorithm structures.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_SensorInit(struct VL53LB_Dev *dev);

/**
 * @brief Configure the ranging mode, distance mode and timing for the
 * VL53LB sensor.
 *
 * @param dev           Pointer to device instance.
 * @param range_config  Pointer to desired range configuration structure.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - HAP error code on host-algorithm failures.
 *  - Core error wrapped by @ref core_err() on low-level failures.
 */
VL53LB_Error VL53LB_SetRangeConfig(struct VL53LB_Dev *dev,
				   struct vl53lb_range_config *range_config);

/**
 * @brief Start ranging on the VL53LB sensor.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_StartRanging(struct VL53LB_Dev *dev);

/**
 * @brief Stop ongoing ranging on the VL53LB sensor.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_StopRanging(struct VL53LB_Dev *dev);

/**
 * @brief Check if new ranging data is ready.
 *
 * @param dev             Pointer to device instance.
 * @param p_is_data_ready Pointer to location where the ready flag
 *                        will be stored (1 = ready, 0 = not ready).
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_CheckForDataReady(struct VL53LB_Dev *dev, uint8_t *p_is_data_ready);

/**
 * @brief Retrieve and process a single ranging result.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - HAP error code on processing failure.
 *  - Core error wrapped by @ref core_err() on I/O failure.
 */
VL53LB_Error VL53LB_GetResult(struct VL53LB_Dev *dev);

/**
 * @brief Configure detection thresholds for the VL53LB sensor.
 *
 * @param dev          Pointer to device instance.
 * @param p_thresholds Pointer to threshold configuration structure.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_SetDetectionThresholds(struct VL53LB_Dev *dev,
					   vl53lb_threshold_config_t *p_thresholds);

/**
 * @brief Read detection thresholds from the VL53LB sensor.
 *
 * @param dev          Pointer to device instance.
 * @param p_thresholds Pointer to structure where thresholds will be stored.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_GetDetectionThresholds(struct VL53LB_Dev *dev,
					   vl53lb_threshold_config_t *p_thresholds);

/**
 * @brief Read and cache NVM calibration data from the device.
 *
 * @param dev  Pointer to device instance.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_ReadNVMCali(struct VL53LB_Dev *dev);

/**
 * @brief Get the unique identifier (UID) of the sensor.
 *
 * @param dev          Pointer to device instance.
 * @param p_sensor_uid Pointer to a 64-bit variable that will receive
 *                          the sensor UID. Must not be NULL.
 *
 * @return
 *  - VL53LB_ERR_NONE on success.
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_GetUID(struct VL53LB_Dev *dev, uint64_t *p_sensor_uid);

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
				   uint32_t buff_size);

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
VL53LB_Error VL53LB_DecodeXtalkBuf(struct VL53LB_Dev *dev, uint8_t *cal_buf, uint8_t *char_buf);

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
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_EnterRetention(struct VL53LB_Dev *dev);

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
 *  - Core error wrapped by @ref core_err() on failure.
 */
VL53LB_Error VL53LB_ExitRetention(struct VL53LB_Dev *dev);
#ifdef __cplusplus
}
#endif

#endif /* VL53LB_DRV_API_H_ */
