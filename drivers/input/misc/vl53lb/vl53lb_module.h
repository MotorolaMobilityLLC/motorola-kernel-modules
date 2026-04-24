/* SPDX-License-Identifier: GPL-2.0-only OR BSD-3-Clause */
/**
 ******************************************************************************
 * @file    vl53lb_module.h
 * @brief   Linux kernel driver data structures for the VL53LB dTOF sensor.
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

#ifndef VL53LB_MODULE_H_
#define VL53LB_MODULE_H_

#include <linux/atomic.h>
#include <linux/miscdevice.h>

#include "vl53lb.h"
#include "vl53lb_api.h"

/**
 * struct vl53lb_drvdata - Per-device driver context for VL53LB kernel module.
 * @client:        I2C client handle associated with this device.
 * @gpio_xshut:    Optional XSHUT (reset/power-down) GPIO descriptor.
 * @gpio_sync:     Optional SYNC GPIO descriptor.
 * @irq:           IRQ number for the sensor interrupt line; -1 if not used.
 * @is_ranging:    Flag indicating whether ranging is currently active.
 * @misc:          Misc device handle used to expose a /dev/vl53lb* node.
 * @input:         Input device handle used to report distance and metadata.
 * @dev_num:       Device number index used to build the misc device name.
 * @devname:       Misc device name buffer (e.g. "vl53lb0").
 * @sensor_uid:    The sensor Unique ID from nvm of VL53LB.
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
 */
struct vl53lb_drvdata {
	struct i2c_client *client;
	struct gpio_desc *gpio_xshut;
	struct gpio_desc *gpio_sync;
	int irq;
	bool is_ranging;
	struct miscdevice misc;
	struct input_dev *input;
	int dev_num;
	char devname[8];
	u64 sensor_uid;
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
};

#endif /* VL53LB_MODULE_H_ */
