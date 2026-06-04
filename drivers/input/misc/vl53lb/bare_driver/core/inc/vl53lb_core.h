/******************************************************************************
 * This file is part of VL53LB Core Driver
 *
 * Copyright (C) 2026, STMicroelectronics
 * All Rights Reserved
 *
 *****************************************************************************/

#ifndef VL53LB_API_H_
#define VL53LB_API_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "platform.h"
#include "vl53lb_regs.h"

#ifndef UNUSED
#define UNUSED(x) (void)(x)
#endif

/** @defgroup VL53LB_core_group VL53LB API main features
 *  @brief VL53LB API main features
 *  @{
 */

/**
 *  @brief Driver version
 */

#define VL53LB_VERSION_MAJOR 0
#define VL53LB_VERSION_MINOR 11
#define VL53LB_VERSION_PATCH 4

#define VL53LB_DEFAULT_ADDRESS (0x52)

/**
 *  @brief Driver error type
 */

#define VL53LB_ERROR_NONE                    ((vl53lb_error_t)0U)
#define VL53LB_ERROR_CONTROL_INTERFACE       ((vl53lb_error_t)13U)
#define VL53LB_ERROR_NEED_CYCLE_RETENTION    ((vl53lb_error_t)236U)
#define VL53LB_ERROR_NEED_FOR_XSHUT_RESET    ((vl53lb_error_t)237U)
#define VL53LB_ERROR_RANGING_ALREADY_STARTED ((vl53lb_error_t)238U)
#define VL53LB_ERROR_RANGING_ALREADY_STOPPED ((vl53lb_error_t)239U)
#define VL53LB_ERROR_START_RANGING_FAILED    ((vl53lb_error_t)240U)
#define VL53LB_ERROR_STOP_RANGING_FAILED     ((vl53lb_error_t)241U)
#define VL53LB_ERROR_BAD_CHKSUM              ((vl53lb_error_t)247U)
#define VL53LB_ERROR_MCU_FLAG                ((vl53lb_error_t)248U)
#define VL53LB_ERROR_NVM_CORRUPTED           ((vl53lb_error_t)249U)
#define VL53LB_ERROR_HOST_NOT_SYNC           ((vl53lb_error_t)250U)
#define VL53LB_ERROR_INVALID_ARGUMENT        ((vl53lb_error_t)253U)
#define VL53LB_ERROR_NOT_IMPLEMENTED         ((vl53lb_error_t)254U)
#define VL53LB_ERROR_TIMEOUT                 ((vl53lb_error_t)255U)

/**
 *  @brief Inner Macro for API. Not for user, only for development.
 */

#define VL53LB_REG_DEVICE_ID ((uint16_t)GO2HOST_STATUS__DEVICE_ID)

/**
 *  @brief Ranging modes defines.
 */
#define VL53LB_RANGING_MODE_CONTINUOUS     ((uint8_t)0U)
#define VL53LB_RANGING_MODE_AUTONOMOUS     ((uint8_t)1U)
#define VL53LB_RANGING_MODE_ULOW_POWER     ((uint8_t)2U)
#define VL53LB_RANGING_MODE_SINGLE_SHOT    ((uint8_t)3U)
#define VL53LB_RANGING_MODE_SPAD_MAP       ((uint8_t)4U)
#define VL53LB_RANGING_MODE_PHASE_TRACKING ((uint8_t)5U)
#define VL53LB_RANGING_MODE_IR_TRANSMIT    ((uint8_t)7U)

/**
 *  @brief Distance modes defines.
 */
#define VL53LB_DISTANCE_MODE_SHORT  ((uint8_t)1U)
#define VL53LB_DISTANCE_MODE_MEDIUM ((uint8_t)4U)
#define VL53LB_DISTANCE_MODE_LONG   ((uint8_t)5U)

/* 128 bins (by default dedicated to the Return array) */
/*	32 bins (by default dedicated to the Reference array) */
#define VL53LB_HISTOGRAM_NB_BINS 128U

/* NVM calibration data size 18 bytes defect_RTN_MPX + 43 bytes of calibrations */
#define NVM_WORDS_DEFECT_RTN_MPX_NB 5U
#define NVM_BYTES_DEFECT_RTN_MPX_NB 18U
#define NVM_WORDS_CALIBRATION_NB    11U
#define NVM_BYTES_CALIBRATION_NB    43U
#define NVM_CALIB_SIZE              (NVM_BYTES_DEFECT_RTN_MPX_NB + NVM_BYTES_CALIBRATION_NB)

/**
 *  @brief defines Software Version
 *  follows the Semantic versioning (https://semver.org/)
 */

typedef struct {
    uint8_t major; /*!< incompatible API changes */
    uint8_t minor; /*!< add functionality in a backward compatible manner */
    uint8_t patch; /*!< backward compatible bug fixes */
} vl53lb_version_t;

/**
 * @brief init params structure to pass to vl53lb_init
 */
typedef struct {
    uint8_t start_stop_use_gpio_not_reg;
} vl53lb_init_param_t;

/**
 *  @brief Packed reading results type
 *  @details uint8_t status                         bit field: 0 status_boot_complete 1 status_error_flag 2
 * status_result_rdy 3 status_cp_collapse 4 status_boot_patch_complete 5 status_warning_flag
 *  @details uint8_t error_code
 *  @details uint8_t warn_code
 *  @details uint8_t stream_count                   0xff is inactive value. When active counts from 0-253 then loops
 * from 128-253
 *  @details int8_t silicon_temperature_start_degc  temperature at start of integration in degree c
 *  @details int8_t silicon_temperature_end_degc    temperature at end of integration in degree c
 *  @details int16_t distance_mm                    14.2 signed
 *  @details uint16_t confidence                    median range snr in 12:4 unsigned
 *  @details uint8_t distance_source                closest (0) or strongest(1) target (as programmed before ranging)
 *  @details int16_t distance_first_edge_mm         14.2 signed
 *  @details uint16_t confidence_first_edge         min range confidence in 12.4 unsigned
 *  @details uint32_t signal_rate_mcps              16.16 format (from 12.12 in the firmware)
 *  @details uint32_t ambient_rate_mcps             16.16 format (from 12.12 in the firmware)
 *  @details uint16_t spad_count                    8.8 format return SPADs enabled weighted by aperture value
 *  @details uint8_t rate_fractional_bits           4:0 fractional bits for signal_rate_mcps, ambient_rate_mcps
 * spad_count
 */

typedef struct {
    uint8_t status;
    uint8_t error_code;
    uint8_t warn_code;
    uint8_t stream_count;
    int8_t silicon_temperature_start_degc;
    int8_t silicon_temperature_end_degc;
    int16_t distance_mm;
    uint16_t confidence;
    uint8_t distance_source;
    int16_t distance_first_edge_mm;
    uint16_t confidence_first_edge;
    uint32_t signal_rate_mcps;
    uint32_t ambient_rate_mcps;
    uint16_t spad_count;
    uint8_t rate_fractional_bits;
} vl53lb_ranging_data_t;

/**
 * @brief Histogram return data
 *  @details uint32_t rtn_ambient_counter           Rtn Summed ambient counts
 *  @details uint32_t bin[VL53LB_HISTOGRAM_NB_BINS] Rtn histogram bins ()
 *  @details uint16_t bin_width_mm                  MCU calculated bin width in mm (7.9 format)
 *  @details uint32_t bin_duration_us               MCU calculated bin duration in us (20.5 format)
 *  @details uint32_t amb_duration_us               MCU calculated ambient duration period in us (20.5 format)
 *  @details uint32_t rng_duration_us               MCU calculated ranging duration period in us (20.5 format)
 *  @details uint32_t pk_duration_us                MCU calculated peak calculation duration period in us (20.5 format)
 *  @details uint32_t amb_events_per_bin_scaler     MCU calculated ambient events per bin scaler (4.20 format)
 */
typedef struct {
    uint32_t ambient_counter;
    uint32_t rtn_hist_bins[VL53LB_HISTOGRAM_NB_BINS];
    uint16_t bin_width_mm;
    uint32_t bin_duration_us;
    uint32_t amb_duration_us;
    uint32_t rng_duration_us;
    uint32_t pk_duration_us;
    uint32_t amb_events_per_bin_scaler;
} vl53lb_histogram_data_t;

/**
 * @brief Raw ranging return data
 */
#define RAW_RANGING_MAX_SIZE (GO1RSLRO_INT_MAP__CRC - GO1HISTRM_INT_MAP__SPARE_0 + 1U)
typedef struct {
    uint8_t data[RAW_RANGING_MAX_SIZE];
} vl53lb_range_packet_t;

/**
 * @brief Raw nvm buffer
 */
typedef struct {
    uint8_t nvm_data[NVM_CALIB_SIZE];
} vl53lb_nvm_calibration_t;

/**
 * @brief This function returns the software driver version.
 * @param p_sw_version : Pointer of structure, containing the software version.
 * @return vl53lb_error_t : 0 if SW version is OK.
 */

vl53lb_error_t vl53lb_get_sw_version(vl53lb_version_t *p_sw_version);

/**
 * @brief This function allow to check the device is present.
 * @param p_dev : pointer to device instance to reach.
 * @param p_is_alive : non zero value if device is found.
 * @return vl53lb_error_t : 0 if communication failed with the device.
 */

vl53lb_error_t vl53lb_is_alive(vl53lb_configuration_t *p_dev, uint8_t *p_is_alive);

/**
 * @brief This function sets a new I2C/I3C address to a sensor. It can be used for
 * example when multiple sensors share the same I2C/I3C bus.
 * @param p_dev : pointer to device instance to update.
 * @param new_address : New I2C/I3C address.
 * @return vl53lb_error_t : 0 if address has been correctly programmed.
 */

vl53lb_error_t vl53lb_set_sensor_address(vl53lb_configuration_t *p_dev, uint8_t new_address);

/**
 * @brief This function is used to get the sensor id of VL53LB.
 * @param p_dev : pointer to device instance.
 * @param p_sensor_id : Sensor id.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_sensor_id(vl53lb_configuration_t *p_dev, uint32_t *p_sensor_id);

/**
 * @brief This function is used to get the sensor Unique ID from nvm of VL53LB.
 *        based on manufactoring data stored in nvm (lot number, die's x/y in wafer etc.)
 * @param p_dev : pointer to device instance.
 * @param p_sensor_uid : Sensor Unique ID.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_sensor_uid(vl53lb_configuration_t *p_dev, uint64_t *p_sensor_uid);

/**
 * @brief This function is used to get the test program FTM version
 *        based on manufactoring data stored in nvm
 * @param p_dev : pointer to device instance.
 * @param p_test_version : raw value for debugging purpose.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_test_version(vl53lb_configuration_t *p_dev, uint32_t *p_test_version);

/**
 * @brief This function is used to initialize the sensor.
 * @param p_dev : pointer to device instance to initialize.
 * @param p_init : pointer to the init param structure with optionnaly patches to load to device
 * @return vl53lb_error_t : 0 if init is OK.
 */

vl53lb_error_t vl53lb_init(vl53lb_configuration_t *p_dev, vl53lb_init_param_t *p_init);

/**
 * @brief This function is used to load a firmware patch.
 * @param p_dev : pointer to device instance.
 * @param start_address : address to send the patch buffer.
 * @param p_bytes : pointer to the patch buffer to send.
 * @param size : size of the patch buffer.
 * @return vl53lb_error_t : 0 if OK.
 */
vl53lb_error_t vl53lb_load_fw_patch(vl53lb_configuration_t *p_dev, uint16_t start_address, uint8_t *p_bytes,
                                    uint16_t size);
/**
 * @brief This function is used to set the config to be used.
 * @param p_dev : pointer to device instance.
 * @param p_config : pointer to the config buffer to be used.
 * @param size_config : size of the config buffer to be used.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_load_config(vl53lb_configuration_t *p_dev, uint8_t *p_config, uint16_t size_config);

/**
 * @brief This function sets the ranging mode.
 * @param p_dev : pointer to device instance.
 * @param ranging_mode : (continuous, autonomous, singleshot, ULP, ...)
 * @param start_stop_gpio_not_reg : 0/1 0 means start/stop operate thanks to register access, 1 means usage of GPIO2
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_set_ranging_mode(vl53lb_configuration_t *p_dev, uint8_t ranging_mode,
                                       uint8_t start_stop_gpio_not_reg);
/**
 * @brief This function gets the current ranging mode.
 * @param p_dev : pointer to device instance.
 * @param p_ranging_mode : current ranging mode setting
 * @param p_start_stop_gpio_not_reg : 0/1
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_ranging_mode(vl53lb_configuration_t *p_dev, uint8_t *p_ranging_mode,
                                       uint8_t *p_start_stop_gpio_not_reg);

/**
 * @brief This function sets new integration time, ranging frequency and TDither Max values
 * @param p_dev : pointer to device instance.
 * @param integration_time_us : integration time setting in micro seconds.
 * @param ranging_frequency_hz : ranging frequency setting 8.8 fixed point format, from 0.1 to 60 Hz
 * @param tdither_max : tdither max value (0 to 127)
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_set_timings(vl53lb_configuration_t *p_dev, uint32_t integration_time_us,
                                  uint16_t ranging_frequency_hz, uint8_t tdither_max);
/**
 * @brief This function gets the current integration time, ranging frequency and TDither Max values
 * @param p_dev : pointer to device instance.
 * @param p_integration_time_us : current integration time setting in micro seconds
 * @param p_ranging_frequency_hz : current ranging frequency setting 8.8 fixed point format
 * @param p_tdither_max : current tdither max value
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_timings(vl53lb_configuration_t *p_dev, uint32_t *p_integration_time_us,
                                  uint16_t *p_ranging_frequency_hz, uint8_t *p_tdither_max);

/**
 * @brief This function calculates the lowest and highest results address depending
 *        on the combination set in vl53lb_set_result_packet function
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_lowest_address : first address of data updated during the ranging
 * @param p_highest_address : last address of data updated during the ranging (similar to the one returned by
 * vl53lb_get_result_end_addr)
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_result_packet_addresses(vl53lb_configuration_t *p_dev, uint16_t *p_lowest_address,
                                                  uint16_t *p_highest_address);
/**
 * @brief This function exposes the address to read to launch the next ranging.
 *        its value depends of the programmation done by vl53lb_set_result_packet()
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_end_address : address to read in order to launch the next ranging.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_result_end_addr(vl53lb_configuration_t *p_dev, uint16_t *p_end_address);

/**
 * @brief This function sets the preferred target between strongest or closest
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param strongest : 1 to report target with strongest signal, 0 for the closest one
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_set_strongest_target(vl53lb_configuration_t *p_dev, uint8_t strongest);

/**
 * @brief This function get the current selection forn target
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_strongest : pointer to the current setting
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_strongest_target(vl53lb_configuration_t *p_dev, uint8_t *p_strongest);

/**
 * @brief This function starts a ranging session. The ranging operation is
 * continuous. The clear interrupt has to be done after each get data to allow
 * the interrupt to raise when the next data is ready.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_start_ranging(vl53lb_configuration_t *p_dev);

/**
 * @brief This function stops the ranging in progress.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @return vl53lb_error_t : 0 if OK. If VL53LB_ERROR_MCU_FLAG is returned,
 * the application shall cycle retention to clear the error and reload GO1 patch if any.
 * If VL53LB_ERROR_HOST_NOT_SYNC is returned, the device is in a state where it can't stop
 * the ranging, the application shall reset the device to recover normal behavior.
 */

vl53lb_error_t vl53lb_stop_ranging(vl53lb_configuration_t *p_dev);

/**
 * @brief This function check if a new data is available by polling a dedicated
 * register.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_data_ready : Pointer containing a flag to know if a
 * data is ready : 0 = no data ready, 1 = data ready.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_check_data_ready(vl53lb_configuration_t *p_dev, uint8_t *p_data_ready);

/**
 * @brief This function gets the results reported by the sensor.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_ranging_data : Pointer of structure filled with the
 * ranging results.
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_ranging_data(vl53lb_configuration_t *p_dev, vl53lb_ranging_data_t *p_ranging_data);

/**
 * @brief This function gets the histogram data.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_histogram_data : raw return array histogram bins values
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_histogram_data(vl53lb_configuration_t *p_dev, vl53lb_histogram_data_t *p_histogram_data);

/**
 * @brief This function gets the raw ranging data.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_range_packet : vl53lb_range_packet_t buffer output with arrays of spare and ranging values
 * @param p_size : actual size of the populated returned buffer depending on config passed
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_range_packet(vl53lb_configuration_t *p_dev, vl53lb_range_packet_t *p_range_packet,
                                       uint16_t *p_size);

/**
 * @brief This function populates the ir control commands sequence(s) to be handled by the driver.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_data : input buffer to pass to the driver
 * @param size : size of the input buffer
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_set_ir_sequences(vl53lb_configuration_t *p_dev, uint32_t *p_data, uint16_t size);

/**
 * @brief This function runs the ir control commands sequence previously set vl53lb_set_ir_sequences.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param index : index to the beginning of the sequence to run
 * @param p_last : returns the last index in the sequence sent to device
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_run_ir_sequence(vl53lb_configuration_t *p_dev, uint16_t index, uint16_t *p_last);

/**
 * @brief This function load the calibration from and returns its content in p_data buffer.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_data : bytes buffers large enough to hold NVM_CALIB_SIZE bytes
 * @param size : size of the buffer passed by the caller for internal check
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_nvm_calibration(vl53lb_configuration_t *p_dev, uint8_t *p_data, uint16_t size);

/**
 * @brief This function load values from nvm beginning at start_addr and returns its content in p_data buffer.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_data : bytes buffers large enough to hold required size (128*4 bytes maximum)
 * @param start_addr : start address in nvm to read from (0 to 127, address is in words of 4 bytes)
 * @param bytes_to_copy : number of bytes to read from nvm
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_read_nvm_values(vl53lb_configuration_t *p_dev, uint8_t *p_data, uint8_t start_addr,
                                      uint16_t bytes_to_copy);

/**
 * @brief This function shall be called before trying to collect ranging data
 * MCU may show an error has occurred through status_error_flag bit in results registers
 * if so the function set p_has_error to 1 and clear the error.
 * @param p_dev : pointer to device instance of selected VL53LB sensor.
 * @param p_status : 8 bits value of the device range metat data status
 * @param p_has_error : value will be 0 if no error, 1 if the MCU detected error while ranging
 * @param p_error_code : contains an error code if p_has_error value is 1
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_check_error(vl53lb_configuration_t *p_dev, uint8_t *p_status, uint8_t *p_has_error,
                                  uint8_t *p_error_code);

/** @} VL53LB_core_group */

/** @defgroup VL53LB_thres_group VL53LB API threshold detection and signaling setup features
 *  @brief VL53LB API threshold detection and signaling setup features
 *  @{
 */

/**
 * vl53lb_threshold_check_mode defines
 */
#define VL53LB_IN_WINDOW         0U
#define VL53LB_OUT_OF_WINDOW     1U
#define VL53LB_LESS_OR_EQUAL_MIN 2U
#define VL53LB_GREATER_THAN_MAX  3U
#define VL53LB_EQUAL_MIN         4U
#define VL53LB_NOT_EQUAL_MIN     5U
#define VL53LB_NO_TARGET         6U

/**
 * @brief Detection thresholds structure type
 * @details notification_mode : 0 - every range notifications 1 - thresholding notifications
 * @details threshold_distance_mode: see vl53lb_threshold_check_mode defines
 * @details threshold_pk_rate_mode: see vl53lb_threshold_check_mode defines
 * @details threshold_no_distance: 0 - no notification if no target, 1 - enable notification if no target
 * @details threshold_distance_select: select the source of measurement to perform the thresholds check, 0 - median
 * range distance, 1- min range distance
 * @details threshold_distance_upper : max checker distance (millimeters in format 14.2)
 * @details threshold_distance_lower : min checker distance (millimeters in format 14.2)
 * @details threshold_pk_rate_upper : max checker peak rate, format depends on the rate fractional bits settings
 * configured (12 - 20)
 * @details threshold_pk_rate_lower : min checker peak rate, format depends on the rate fractional bits settings
 * configured (12 - 20)
 * @details threshold_snr_confidence_threshold : threshold on snr OR confidence to define not
 * target in 12.4 format.
 * this threshold is compared depending on threshold_distance_select value, if 0 then the value of median of the
 * median range SNR is compared to threshold_snr_confidence_threshold value. if 1 then the value of min range
 * confidence is compared to threshold_snr_confidence_threshold value. If a target had been found, then the distance
 * and peak thresholds would be run after this check.
 */

typedef struct {
    uint8_t notification_mode;
    uint8_t threshold_distance_mode;
    uint8_t threshold_pk_rate_mode;
    uint8_t threshold_no_distance;
    uint8_t threshold_distance_select;
    uint16_t threshold_distance_upper;
    uint16_t threshold_distance_lower;
    uint32_t threshold_pk_rate_upper;
    uint32_t threshold_pk_rate_lower;
    uint16_t threshold_snr_confidence_threshold;
} vl53lb_threshold_config_t;

/**
 * @brief This function sets new detection thresholds. The detection
 * thresholds can be programmed to generate an interrupt on GPIO, only
 * when a condition on distance is reach.
 * @param p_dev : pointer to device instance to reach.
 * @param p_thresholds : pointer to thresholds setting structure
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_set_detection_thresholds(vl53lb_configuration_t *p_dev, vl53lb_threshold_config_t *p_thresholds);

/**
 * @brief This function gets the current detection thresholds.
 * @param p_dev : pointer to device instance to reach.
 * @param p_thresholds : pointer to thresholds setting structure
 * @return vl53lb_error_t : 0 if OK.
 */

vl53lb_error_t vl53lb_get_detection_thresholds(vl53lb_configuration_t *p_dev, vl53lb_threshold_config_t *p_thresholds);

/** @} VL53LB_thres_group */

#ifdef __cplusplus
}
#endif

#endif /* VL53LB_API_H_ */
