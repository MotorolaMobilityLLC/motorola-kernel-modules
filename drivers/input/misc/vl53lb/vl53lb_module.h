/**
 ******************************************************************************
 * @file    vl53lb_module.h
 * @brief   Linux kernel driver data structures for the VL53LB dTOF sensor.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics
 * All rights reserved.
 *
 ******************************************************************************
 */

#ifndef VL53LB_MODULE_H_
#define VL53LB_MODULE_H_

#include <linux/atomic.h>
#include <linux/miscdevice.h>

#include "vl53lb.h"
#include "vl53lb_api.h"

/**
 * enum vl53lb_state - Internal driver state machine.
 * @PROBE_STATE:   Driver has probed the device, but sensor initialization
 *                 has not been completed yet.
 * @INIT_STATE:    Sensor has been initialized and is ready to be configured
 *                 or started.
 * @RANGING_STATE: Sensor is actively performing ranging measurements.
 * @STOP_STATE:    Sensor is initialized but ranging is currently stopped.
 */
enum vl53lb_state {
	PROBE_STATE = 0,
	INIT_STATE = 1,
	RANGING_STATE = 2,
	STOP_STATE = 3
};

/**
 * enum vl53lb_suspend_power - Power mode used during runtime suspend.
 * @ULP_MODE:        Ultra-low-power mode controlled through XSHUT.
 * @RETENTION_MODE:  Retention mode controlled through SYNC/retention support.
 * @SW_STDBY_MODE:   Software standby mode without dedicated external GPIO.
 * @INVALID_PWR_MODE: Sentinel value used for validation.
 */
enum vl53lb_suspend_power {
	ULP_MODE = 0,
	RETENTION_MODE = 1,
	SW_STDBY_MODE = 2,
	INVALID_PWR_MODE = 3
};

/**
 * struct vl53lb_drvdata - Per-device driver context for VL53LB kernel module.
 * @client:        I2C client handle associated with this device.
 * @gpio_xshut:    Optional XSHUT (reset/power-down) GPIO descriptor.
 * @gpio_sync:     Optional SYNC GPIO descriptor.
 * @irq:           IRQ number for the sensor interrupt line; -1 if not used.
 * @misc:          Misc device handle used to expose a /dev/vl53lb* node.
 * @input:         Input device handle used to report distance and metadata.
 * @dev_num:       Device number index used to build the misc device name.
 * @devname:       Misc device name buffer (e.g. "vl53lb0").
 * @sensor_uid:    Unique sensor ID read from the VL53LB NVM.
 * @test_version:  Test program FMT version read from the VL53LB NVM.
 * @polling_time:  Polling period in ms; 0 means pure interrupt-driven mode.
 * @dwork:         Delayed work item for periodic data polling/processing.
 * @lock:          Mutex protecting shared driver state.
 * @completion:    Completion used to signal availability of a new measurement
 *                 to blocking IOCTL callers.
 * @dev:           High-level VL53LB device instance (API core + HAP context).
 * @range_mode:    Current ranging mode configured for the device.
 * @distance_mode: Current distance mode configured for the device.
 * @range_timing:  Current ranging timing configuration (rate + integration).
 * @is_threshold:  Flag indicating whether detection threshold is enabled.
 * @threshold:     Current detection threshold configuration.
 * @range_data:    Last processed range result cached for user-space access.
 * @flush_todo:    Number of flush requests issued by the upper layers.
 * @flush_count:   Number of flush-complete events reported so far.
 * @suspend_power: Power mode selected for runtime suspend transitions.
 * @sensor_state:  Current internal sensor state tracked by the driver.
 * @resume_reinit: Flag indicating whether the sensor needs re-initialization after resume.
 * @debug:         Debug flag to dump raw data.
 * @shutting_down: Flag indicating whether the driver is in the process of shutting down.
 */
struct vl53lb_drvdata {
	struct i2c_client *client;
	struct gpio_desc *gpio_xshut;
	struct gpio_desc *gpio_sync;
	int irq;
	struct miscdevice misc;
	struct input_dev *input;
	int dev_num;
	char devname[32];
	u64 sensor_uid;
	u32 test_version;
	u32 polling_time;
	struct delayed_work dwork;
	struct mutex lock;
	struct completion completion;
	struct VL53LB_Dev dev;
	u8 range_mode;
	u8 distance_mode;
	struct vl53lb_range_timing range_timing;
	bool is_threshold;
	vl53lb_threshold_config_t threshold;
	struct vl53lb_range_data range_data;
	u32 flush_todo;
	u32 flush_count;
	enum vl53lb_suspend_power suspend_power;
	u32 sensor_state;
	bool resume_reinit;
	bool shutting_down;
	u8 debug;
};

#endif /* VL53LB_MODULE_H_ */
