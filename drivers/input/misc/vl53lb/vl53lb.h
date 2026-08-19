/**
 ******************************************************************************
 * @file    vl53lb.h
 * @brief   Public user-space interface definitions for the VL53LB dTOF driver.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics
 * All rights reserved.
 *
 ******************************************************************************
 */

#ifndef VL53LB_H_
#define VL53LB_H_

/*
 * Remap standard EV_ABS codes (ABS_*) to VL53LB-specific semantic axes.
 *
 * These aliases are used when reporting VL53LB measurement data via the
 * input subsystem. Each macro corresponds to one EV_ABS axis:
 *
 *  - ABS_TIMESTAMP_SEC      : Measurement timestamp, seconds part.
 *  - ABS_TIMESTAMP_USEC     : Measurement timestamp, microseconds part.
 *
 *  - ABS_OBJ0_DIST_SIGMA    : Object 0 distance [31:16] and range_sigma [15: 0].
 *  - ABS_OBJ1_DIST_SIGMA    : Object 1 distance [31:16] and range_sigma [15: 0].
 *
 *  - ABS_OBJ0_NEAR_FAR      : Object 0 near limit [31:16] and far limit [15: 0].
 *  - ABS_OBJ1_NEAR_FAR      : Object 1 near limit [31:16] and far limit [15: 0].
 *
 *  - ABS_OBJ0_SIGNAL_RATE   : Object 0 signal rate (MCPS).
 *                             Fixed-point: value / (1 << rtn_rate_fractional_bits).
 *  - ABS_OBJ1_SIGNAL_RATE   : Object 1 signal rate (MCPS).
 *                             Fixed-point: value / (1 << rtn_rate_fractional_bits).
 *  - ABS_AMBIENT_RATE       : Ambient rate (MCPS).
 *                             Fixed-point: value / (1 << rtn_rate_fractional_bits).
 *  - ABS_SPAD_COUNT_STATUS  : SPAD count and range status packed value.
 *                             [31:16] spad_count
 *                             [15: 8] range_status of object 1
 *                             [ 7: 0] range_status of object 0
 *  - ABS_XC_SC_OBJ_NUM_ROI  : Packed value with    [23:16] xtalk_change
 *                             [15: 8] stream_count [ 7: 6] num_obj
 *                             [ 5: 2] roi_num      [ 1: 0] roi_status
 *  - ABS_DMAX_FRAC_BITS     : DMAX and fractional bits packed value.
 *                             [31:16] dmax         [15: 0] rtn_rate_fractional_bits
 *  - ABS_XTALK_VALUE        : Crosstalk value (cps per SPAD).
 *  - ABS_FLUSH              : Flush event indicator.
 */
#define ABS_TIMESTAMP_SEC ABS_HAT0X
#define ABS_TIMESTAMP_USEC ABS_HAT0Y
#define ABS_OBJ0_DIST_SIGMA ABS_HAT1X
#define ABS_OBJ1_DIST_SIGMA ABS_HAT2X
#define ABS_OBJ0_NEAR_FAR ABS_HAT1Y
#define ABS_OBJ1_NEAR_FAR ABS_HAT2Y
#define ABS_OBJ0_SIGNAL_RATE ABS_HAT3X
#define ABS_OBJ1_SIGNAL_RATE ABS_HAT3Y
#define ABS_AMBIENT_RATE ABS_THROTTLE
#define ABS_SPAD_COUNT_STATUS ABS_RUDDER
#define ABS_XC_SC_OBJ_NUM_ROI ABS_WHEEL
#define ABS_DMAX_FRAC_BITS ABS_GAS
#define ABS_XTALK_VALUE ABS_BRAKE
#ifdef MOT_DRV_TOF
#define ABS_FLUSH ABS_MISC
#else
#define ABS_FLUSH ABS_PRESSURE
#endif

/* Fixed-point scale factors for converting measurement fields to float.
 * Each factor represents 2^(number_of_fractional_bits) used as divisor
 * when interpreting the corresponding fixed-point value.
 *
 * Example:
 *   float distance_mm = (float)distance_mm / RANGE_SCALE_FACTOR;
 */
#define RANGE_SCALE_FACTOR (1u << 2u)
#define REFLECTANCE_SCALE_FACTOR (1u << 2u)
#define SNR_SCALE_FACTOR (1u << 4u)
#define SIGMA_SCALE_FACTOR (1u << 6u)
#define SPAD_SCALE_FACTOR (1u << 8u)
#define RATE_SCALE_FACTOR (1u << 12u)

/**
 * struct vl53lb_range_timing - Ranging timing configuration.
 * @range_rate_hz:       Ranging rate in Hz (measurements per second).
 *                       From 1Hz to 60Hz.
 * @integration_time_us: Integration time in microseconds per measurement.
 *                       From 10us to  1000000 / range_rate_hz.
 */
struct vl53lb_range_timing {
	__u32 range_rate_hz;
	__u32 integration_time_us;
};

/**
 * struct vl53lb_detection_thd - Distance threshold configuration.
 * @enable:              Enable or disable threshold detection.
 * @distance_mode:       Distance detection mode.
 *                       0 = IN_WINDOW, 1 = OUT_OF_WINDOW, 2 = LESS_OR_EQUAL_MIN,
 *                       3 = GREATER_THAN_MAX, 4 = EQUAL_MIN, 5 = NOT_EQUAL_MIN,
 *                       6 = NO_TARGET.
 * @distance_select:     Select the source of distance
 *                       0 = Median range distance, 1 = Min range distance.
 * @pk_rate_mode:        Peak rate detection mode.
 *                       0 = IN_WINDOW, 1 = OUT_OF_WINDOW, 2 = LESS_OR_EQUAL_MIN,
 *                       3 = GREATER_THAN_MAX, 4 = EQUAL_MIN, 5 = NOT_EQUAL_MIN,
 *                       6 = NO_TARGET.
 * @distance_low_mm:     Lower distance threshold in millimetres.
 * @distance_high_mm:    Upper distance threshold in millimetres.
 * @pk_rate_low:         Lower peak rate threshold in fixed-point MCPS
 *                       (scaled by RATE_SCALE_FACTOR).
 * @pk_rate_high:        Upper peak rate threshold in fixed-point MCPS
 *                       (scaled by RATE_SCALE_FACTOR).
 * @snr_threshold:       SNR threshold in fixed-point units
 *                       (scaled by SNR_SCALE_FACTOR).
 * @notify_no_target:    Enable / Disable notification if no target
 *                       0 = Disable notification, 1 = Enable notification.
 *
 * A target is first matched against the distance criteria and the peak rate
 * criteria independently, according to @distance_mode/@distance_low_mm/
 * @distance_high_mm and @pk_rate_mode/@pk_rate_low/@pk_rate_high.
 *
 * The intermediate target set is the union of the targets matching either the
 * distance criteria or the peak rate criteria. This combined set is then
 * filtered using @snr_threshold, and only targets greater than or equal to
 * @snr_threshold are kept as final valid targets.
 */
struct vl53lb_detection_thd {
	__u8 enable;
	__u8 distance_mode;
	__u8 distance_select;
	__u8 pk_rate_mode;
	__u16 distance_low_mm;
	__u16 distance_high_mm;
	__u32 pk_rate_low;
	__u32 pk_rate_high;
	__u16 snr_threshold;
	__u16 notify_no_target;
};

/**
 * enum vl53lb_param_id - Parameter identifiers for IOCTL get/set operations.
 * @RANGE_MODE:     Ranging mode (e.g. 0 = Continuous mode, 1 = Autonomous mode).
 * @DISTANCE_MODE:  Distance mode (e.g. 0 = SHORT, 1 = MEDIUM, 2 = LONG).
 * @RANGE_TIMING:   Ranging timing (rate + integration time).
 * @DETECTION_THD:  Detection threshold.
 */
enum vl53lb_param_id {
	RANGE_MODE = 0,
	DISTANCE_MODE = 1,
	RANGE_TIMING = 2,
	DETECTION_THD = 3,
};

/**
 * struct vl53lb_param - Generic parameter container for IOCTL operations.
 * @id: Parameter ID selecting which union member in @u is valid.
 * @u.range_mode:    Ranging mode value (0 = Continuous mode, 1 = Autonomous mode).
 * @u.distance_mode: Distance mode value.
 * @u.range_timing:  Ranging timing configuration.
 * @u.detection_thd: Distance threshold configuration.
 * @u.reserved:      Reserved for future parameter types
 */
struct vl53lb_param {
	__u32 id;
	union {
		__u32 range_mode;
		__u32 distance_mode;
		struct vl53lb_range_timing range_timing;
		struct vl53lb_detection_thd detection_thd;
		__u8 reserved[20];
	} u;
};

/**
 * struct vl53lb_target_data - Per-target range data.
 * @range_status:               Target status code defined by the VL53LB HAP.
 *                              0 ~ 4 = INVALID, 5 = VALID, 6 = VALID_1ST_RNG,
 *                              9 = VALID_MERGED_PULSE, 17 = VALID_PILE_UP,
 *                              19 = VALID_CLIPPED, 20 = VALID_XTALK.
 * @reserved:                   Reserved bytes
 * @distance_mm:                Measured distance in millimetres.
 * @range_mm_min:               Estimated minimum distance of the range
 *                               interval in millimetres.
 * @range_mm_max:               Estimated maximum distance of the range
 *                               interval in millimetres.
 * @range_sigma_mm:             Estimated range uncertainty (sigma) in
 *                               millimetres.
 * @signal_rate_mcps_per_spad:  Peak signal rate in mega counts per second
 *                               per SPAD (fixed point per HAP definition).
 * @range_snr:                  Signal-to-noise ratio for the target (unit
 *                               as defined by the HAP results structure).
 * @reflectance_pc:             Estimated target reflectance in percent
 *                               (fixed point per HAP definition).
 */
struct vl53lb_target_data {
	__u8 range_status;
	__u8 reserved[3];
	__s16 distance_mm;
	__s16 range_mm_min;
	__s16 range_mm_max;
	__u16 range_sigma_mm;
	__u32 signal_rate_mcps_per_spad;
	__u16 range_snr;
	__u16 reflectance_pc;
};

/**
 * struct vl53lb_range_data - Range result data reported to user space.
 * @time_stamp_us:              Timestamp in microseconds (system time).
 * @ambient_rate_mcps_per_spad: Ambient rate (MCPS) per SPAD (fixed‑point,
 *                               see @rtn_rate_fractional_bits).
 * @rtn_rate_fractional_bits:   Number of fractional bits used for rate
 *                               fields in this result.
 * @spad_count:                 Effective SPAD count used for the measurement.
 * @dmax:                       Estimated maximum range (DMAX) in millimetres.
 * @stream_count:               Frame/stream counter provided by device.
 * @xtalk_change:               Crosstalk-change flag; when non-zero indicates
 *                               that a new internal xtalk value has been
 *                               computed since the last report.
 * @xtalk_value:                Current applied crosstalk value in cps/SPAD.
 * @xtalk_monitor:              Current monitored crosstalk value in cps/SPAD.
 * @reserved:                   Reserved for future range data
 * @num_obj:                    Number of valid targets stored in @target[]
 *                               (0..8).
 * @target:                     Per-target result array; only the first
 *                               @num_obj entries are valid.
 */
struct vl53lb_range_data {
	__u64 time_stamp_us;
	__u32 ambient_rate_mcps_per_spad;
	__u16 rtn_rate_fractional_bits;
	__u16 spad_count;
	__u16 dmax;
	__u8 stream_count;
	__u8 xtalk_change;
	__u32 xtalk_value;
	__u32 xtalk_monitor;
	__u8 reserved[3];
	__u8 num_obj;
	struct vl53lb_target_data target[8];
};

/**
 * struct vl53lb_xtalk_cali - Crosstalk calibration parameters and outputs.
 * @in_distance_mode:  Input: distance mode used for calibration
 *                      (0 = SHORT, 1 = MEDIUM, 2 = LONG).
 * @in_reserved:       Input: reserved for future parameters
 * @out_xtalk_value:   Output: calibrated xtalk in cps per SPAD (scaled integer).
 * @out_reserved:      Output: reserved for future outputs
 * @out_cal_buf:       Output: encoded crosstalk calibration buffer
 *                      (RATE_AND_SHAPE, size = 30 bytes).
 * @out_char_buf:      Output: encoded crosstalk characterization buffer
 *                      (full characterization, size = 452 bytes).
 */
struct vl53lb_xtalk_cali {
	__u8 in_distance_mode;
	__u8 in_reserved[3];
	__u32 out_xtalk_value;
	__u8 out_reserved[2];
	__u8 out_cal_buf[30];
	__u8 out_char_buf[452];
};

/**
 * struct vl53lb_xtalk_data - Crosstalk calibration data per distance mode.
 * @is_xtalk: Per-distance-mode validity flags; for each distance mode index
 *             (0 = SHORT, 1 = MEDIUM, 2 = LONG) this entry is true if a
 *             valid xtalk calibration buffer is present in @cal_buf.
 * @cal_buf:  Per-distance-mode encoded crosstalk calibration buffers,
 *             one 30-byte buffer per distance mode (same indexing as @is_xtalk).
 */
struct vl53lb_xtalk_data {
	__u8 is_xtalk[3];
	__u8 cal_buf[3][30];
};

/**
 * struct vl53lb_nvm_cal_data - NVM calibration data.
 * @data: Calibration data buffer (61 bytes).
 */
struct vl53lb_nvm_cal_data {
	__u8 data[61];
};

/**
 * struct vl53lb_config_data - Configuration data.
 * @data: Configuration data buffer (193 bytes).
 */
struct vl53lb_config_data {
	__u8 data[193];
};

/**
 * struct vl53lb_adaptive_buf - Adaptive xtalk data
 * @data: Adaptive xtalk data buffer (40 bytes).
 */
struct vl53lb_adaptive_buf {
	__u8 data[40];
};

/*
 * IOCTL command definitions
 */

/**
 * IOCTL_SENSOR_INIT - Initialize the VL53LB sensor.
 *
 * Direction: write-only
 * Argument : u32 (driver-specific, e.g. GPIO vs register control).
 */
#define IOCTL_SENSOR_INIT _IOW('a', 0x01, __u32)

/**
 * IOCTL_RANGING - Start or stop ranging.
 *
 * Direction: write-only
 * Argument : u32 (0 = stop, non-zero = start).
 */
#define IOCTL_RANGING _IOW('a', 0x02, __u32)

/**
 * IOCTL_GET_ENABLED - Get current ranging enabled state.
 *
 * Direction: read-only
 * Argument : u32 (0 = disabled, 1 = enabled).
 */
#define IOCTL_GET_ENABLED _IOR('a', 0x03, __u32)

/**
 * IOCTL_GET_RESULT - Get the latest measurement result.
 *
 * Direction: read-only
 * Argument : struct vl53lb_range_data
 */
#define IOCTL_GET_RESULT _IOR('a', 0x04, struct vl53lb_range_data)

/**
 * IOCTL_GET_PARAM - Get a configuration parameter.
 *
 * Direction: read-only
 * Argument : struct vl53lb_param
 */
#define IOCTL_GET_PARAM _IOR('a', 0x05, struct vl53lb_param)

/**
 * IOCTL_SET_PARAM - Set a configuration parameter.
 *
 * Direction: write-only
 * Argument : struct vl53lb_param
 */
#define IOCTL_SET_PARAM _IOW('a', 0x06, struct vl53lb_param)

/**
 * IOCTL_GET_UID - Get the unique sensor ID.
 *
 * Direction: read-only
 * Argument : u64
 */
#define IOCTL_GET_UID _IOR('a', 0x07, __u64)

/**
 * IOCTL_XTALK_CALI - Run crosstalk calibration and retrieve results.
 *
 * Direction: read/write
 * Argument : struct vl53lb_xtalk_cali
 */
#define IOCTL_XTALK_CALI _IOWR('a', 0x08, struct vl53lb_xtalk_cali)

/**
 * IOCTL_SET_DELAY - Set polling delay in milliseconds.
 *
 * Direction: write-only
 * Argument : u32 polling time in ms (must be non-zero).
 */
#define IOCTL_SET_DELAY _IOW('a', 0x09, __u32)

/**
 * IOCTL_FLUSH - Flush pending results / notify clients.
 *
 * Direction: no argument.
 */
#define IOCTL_FLUSH _IO('a', 0x0a)

/**
 * IOCTL_SET_XTALK - Set crosstalk calibration data for all distance modes.
 *
 * Direction: write-only
 * Argument : struct vl53lb_xtalk_data
 */
#define IOCTL_SET_XTALK _IOW('a', 0x0b, struct vl53lb_xtalk_data)

/**
 * IOCTL_SET_SUSPEND_POWER - Configure the power mode during suspend.
 *
 * Direction: write-only
 * Argument : u32
 *            0 = ULP_MODE;
 *            1 = RETENTION_MODE;
 *            2 = SW_STDBY_MODE;
 */
#define IOCTL_SET_SUSPEND_POWER _IOW('a', 0x0c, __u32)

/**
 * IOCTL_GET_NVM_CAL - Get NVM calibration data.
 *
 * Direction: read-only
 * Argument : struct vl53lb_nvm_cal_data
 */
#define IOCTL_GET_NVM_CAL _IOR('a', 0x0d, struct vl53lb_nvm_cal_data)

/**
 * IOCTL_GET_CONFIG - Get configuration data.
 *
 * Direction: read-only
 * Argument : struct vl53lb_config_data
 */
#define IOCTL_GET_CONFIG _IOR('a', 0x0e, struct vl53lb_config_data)

/**
 * IOCTL_GET_ADAPTIVE_BUF - Get adaptive xtalk data.
 *
 * Direction: read-only
 * Argument : struct vl53lb_adaptive_buf
 */
#define IOCTL_GET_ADAPTIVE_BUF _IOR('a', 0x0f, struct vl53lb_adaptive_buf)

/**
 * IOCTL_GET_TEST_VERSION - Get the test program FMT version.
 *
 * Direction: read-only
 * Argument : __u32
 */
#define IOCTL_GET_TEST_VERSION _IOR('a', 0x10, __u32)

#endif /* VL53LB_H_ */
