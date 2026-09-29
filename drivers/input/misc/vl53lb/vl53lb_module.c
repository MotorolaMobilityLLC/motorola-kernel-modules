/**
 ******************************************************************************
 * @file    vl53lb_module.c
 * @brief   Linux kernel I2C driver for the VL53LB dTOF sensor.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics
 * All rights reserved.
 *
 ******************************************************************************
 */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/time.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/pm_runtime.h>

#include "platform.h"
#include "vl53lb_module.h"

#define VL53LB_DRIVER_VERSION "1.2.0"
#define VL53LB_DEVICE_ID 0x53334C42
#define VL53LB_POLLING_MARGIN_MS 1
#define VL53LB_RANGE_RATE_MIN_HZ 1
#define VL53LB_RANGE_RATE_MAX_HZ 60
#define VL53LB_INTEGRATION_MIN_US 10
#define VL53LB_AUTOSUSPEND_MS 1000

#define vl53lb_err(drvdata, fmt, ...) dev_err(&(drvdata)->client->dev, fmt, ##__VA_ARGS__)
#define vl53lb_warn(drvdata, fmt, ...) dev_warn(&(drvdata)->client->dev, fmt, ##__VA_ARGS__)
#define vl53lb_info(drvdata, fmt, ...) dev_info(&(drvdata)->client->dev, fmt, ##__VA_ARGS__)
#define vl53lb_dbg(drvdata, fmt, ...) dev_dbg(&(drvdata)->client->dev, fmt, ##__VA_ARGS__)

static long vl53lb_set_param(struct vl53lb_drvdata *drvdata, struct vl53lb_param *param);
static long vl53lb_set_enable(struct vl53lb_drvdata *drvdata, u32 enable);
static void vl53lb_insert_flush_events(struct vl53lb_drvdata *drvdata);
static void vl53lb_flush(struct vl53lb_drvdata *drvdata);
static long vl53lb_set_delay(struct vl53lb_drvdata *drvdata, u32 delay_ms);
static long vl53lb_set_xtalk(struct vl53lb_drvdata *drvdata, struct vl53lb_xtalk_data *xtalk_data);
static long vl53lb_init_sensor(struct vl53lb_drvdata *drvdata, u32 use_gpio2);
static u32 vl53lb_get_enabled(struct vl53lb_drvdata *drvdata);

/**
 * sensor_uid_show() - Show the sensor UID via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the UID string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t sensor_uid_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	return scnprintf(buf, PAGE_SIZE, "0x%016llx\n", (unsigned long long)drvdata->sensor_uid);
}

static DEVICE_ATTR_RO(sensor_uid);

/**
 * polling_time_show() - Show current polling time via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the polling time string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t polling_time_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	u32 polling_time;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	mutex_lock(&drvdata->lock);
	polling_time = drvdata->polling_time;
	mutex_unlock(&drvdata->lock);
	return scnprintf(buf, PAGE_SIZE, "%u\n", polling_time);
}

/**
 * polling_time_store() - Set polling time via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing the new polling time.
 * @count: Length of @buf.
 *
 * The polling time is expressed in milliseconds. If set to 0,
 * pure interrupt mode is expected (no periodic polling).
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t polling_time_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	int ret;
	u32 val;
	u32 min_period;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid polling time syntax\n", __func__);
		return ret;
	}
	mutex_lock(&drvdata->lock);
	min_period = 1000 / drvdata->range_timing.range_rate_hz + VL53LB_POLLING_MARGIN_MS;
	if (val > 0 && val < min_period) {
		dev_warn(dev, "polling_time %u ms < sensor period %u ms; data may be not ready\n",
			 val, min_period);
	}
	drvdata->polling_time = val;
	mutex_unlock(&drvdata->lock);
	dev_info(dev, "polling_time: %u\n", val);
	return count;
}

static DEVICE_ATTR_RW(polling_time);

/**
 * enable_ps_sensor_show() - Show current ranging enable state via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the enable state string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t enable_ps_sensor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 enabled;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	enabled = vl53lb_get_enabled(drvdata);
	return scnprintf(buf, PAGE_SIZE, "%u\n", enabled);
}

/**
 * enable_ps_sensor_store() - Enable or disable ranging via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Input buffer containing "0" or "1".
 * @count: Length of @buf.
 *
 * The "enable" attribute uses 0 to stop ranging and
 * any non-zero value to start ranging.
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t enable_ps_sensor_store(struct device *dev, struct device_attribute *attr,
				      const char *buf, size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid enable/disable sensor syntax\n", __func__);
		return ret;
	}

	ret = vl53lb_set_enable(drvdata, val);
	if (ret) {
		dev_err(dev, "%s: failed to set enable=%u, ret=%ld\n", __func__, val, ret);
		return ret;
	}

	return count;
}

static DEVICE_ATTR_RW(enable_ps_sensor);

/**
 * range_mode_show() - Expose current range mode via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the range mode string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t range_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u8 mode;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	mutex_lock(&drvdata->lock);
	mode = drvdata->range_mode;
	mutex_unlock(&drvdata->lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", mode);
}

/**
 * range_mode_store() - Set range mode via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing the new range mode value.
 * @count: Length of @buf.
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t range_mode_store(struct device *dev, struct device_attribute *attr, const char *buf,
				size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;
	struct vl53lb_param param;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid range_mode syntax\n", __func__);
		return ret;
	}

	param.id = RANGE_MODE;
	param.u.range_mode = val;
	ret = vl53lb_set_param(drvdata, &param);
	if (ret) {
		dev_err(dev, "%s: failed to set range_mode=%u, ret=%ld\n", __func__, val, ret);
		return ret;
	}

	return count;
}

static DEVICE_ATTR_RW(range_mode);

/**
 * distance_mode_show() - Expose current distance mode via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the distance mode string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t distance_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u8 mode;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	mutex_lock(&drvdata->lock);
	mode = drvdata->distance_mode;
	mutex_unlock(&drvdata->lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", mode);
}

/**
 * distance_mode_store() - Set distance mode via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing the new distance mode value.
 * @count: Length of @buf.
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t distance_mode_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;
	struct vl53lb_param param;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid distance_mode syntax\n", __func__);
		return ret;
	}

	param.id = DISTANCE_MODE;
	param.u.distance_mode = val;
	ret = vl53lb_set_param(drvdata, &param);
	if (ret) {
		dev_err(dev, "%s: failed to set distance_mode=%u, ret=%ld\n", __func__, val, ret);
		return ret;
	}

	return count;
}

static DEVICE_ATTR_RW(distance_mode);

/**
 * range_timing_show() - Expose range timing parameters via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the timing configuration string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t range_timing_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 range_rate_hz;
	u32 integration_time_us;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	mutex_lock(&drvdata->lock);
	range_rate_hz = drvdata->range_timing.range_rate_hz;
	integration_time_us = drvdata->range_timing.integration_time_us;
	mutex_unlock(&drvdata->lock);

	return scnprintf(buf, PAGE_SIZE, "%u %u\n", integration_time_us, range_rate_hz);
}

/**
 * range_timing_store() - Set range timing parameters via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing timing configuration.
 * @count: Length of @buf.
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t range_timing_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 range_rate_hz;
	u32 integration_time_us;
	long ret;
	struct vl53lb_param param;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = sscanf(buf, "%u %u", &integration_time_us, &range_rate_hz);
	if (ret != 2) {
		dev_err(dev, "%s: invalid range_timing syntax\n", __func__);
		return -EINVAL;
	}

	param.id = RANGE_TIMING;
	param.u.range_timing.range_rate_hz = range_rate_hz;
	param.u.range_timing.integration_time_us = integration_time_us;
	ret = vl53lb_set_param(drvdata, &param);
	if (ret) {
		dev_err(dev, "%s: failed to set range_timing=[%uus, %uHz] ret=%ld\n", __func__,
			integration_time_us, range_rate_hz, ret);
		return ret;
	}

	return count;
}

static DEVICE_ATTR_RW(range_timing);

/**
 * set_delay_ms_show() - Show current measurement interval via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the delay in milliseconds.
 *
 * The returned value is derived from the current sensor ranging rate:
 *    delay_ms = 1000 / range_rate_hz
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t set_delay_ms_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 delay_ms;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	mutex_lock(&drvdata->lock);
	delay_ms = 1000 / drvdata->range_timing.range_rate_hz;
	mutex_unlock(&drvdata->lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", delay_ms);
}

/**
 * set_delay_ms_store() - Set measurement interval via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Input buffer containing the desired delay in milliseconds.
 * @count: Length of @buf.
 *
 * It sets the sensor's measurement interval (range_rate_hz) based
 * on the requested @delay_ms
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t set_delay_ms_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid delay_ms syntax\n", __func__);
		return ret;
	}

	ret = vl53lb_set_delay(drvdata, val);
	if (ret) {
		dev_err(dev, "%s: failed to set delay_ms=%u, ret=%ld\n", __func__, val, ret);
		return ret;
	}

	return count;
}

static DEVICE_ATTR_RW(set_delay_ms);

/**
 * do_flush_store() - Trigger a flush event via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer (content ignored).
 * @count: Length of @buf.
 *
 * Increments the internal flush counter so that a flush-complete event
 * (ABS_FLUSH) will be generated on the next data-ready or immediately
 * if the sensor is not currently ranging. This mirrors the IOCTL_FLUSH
 * behaviour used by Android Sensor HAL.
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t do_flush_store(struct device *dev, struct device_attribute *attr, const char *buf,
			      size_t count)
{
	(void)attr;
	(void)buf;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	vl53lb_flush(drvdata);

	return count;
}

static DEVICE_ATTR_WO(do_flush);

/**
 * init_store() - Initialize the sensor via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing the start/stop control selection.
 * @count: Length of @buf.
 *
 * The accepted value is passed to vl53lb_init_sensor():
 *   0 = use internal register control
 *   1 = use GPIO2 as start/stop control
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t init_store(struct device *dev, struct device_attribute *attr, const char *buf,
			  size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid init syntax\n", __func__);
		return ret;
	}
	ret = vl53lb_init_sensor(drvdata, val);
	if (ret) {
		dev_err(dev, "%s: failed to init(%u), ret=%ld\n", __func__, val, ret);
		return ret;
	}

	return count;
}

static DEVICE_ATTR_WO(init);

/**
 * suspend_power_show() - Show current power mode via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the delay in milliseconds.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t suspend_power_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 suspend_power;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	mutex_lock(&drvdata->lock);
	suspend_power = (u32)drvdata->suspend_power;
	mutex_unlock(&drvdata->lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", suspend_power);
}

/**
 * suspend_power_store() - Set the runtime suspend power mode via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing the desired suspend power mode.
 * @count: Length of @buf.
 *
 * Accepted values:
 *   0 = ULP_MODE
 *   1 = RETENTION_MODE
 *   2 = SW_STDBY_MODE
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t suspend_power_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid suspend_power syntax\n", __func__);
		return ret;
	}
	if (val >= INVALID_PWR_MODE || (val == ULP_MODE && !drvdata->gpio_xshut) ||
	    (val == RETENTION_MODE && !drvdata->gpio_sync)) {
		dev_err(dev, "%s: fail to set the power mode = %u\n", __func__, val);
		return -EINVAL;
	}

	ret = pm_runtime_resume_and_get(&drvdata->client->dev);
	if (ret < 0) {
		dev_err(dev, "%s: pm resume failed: %d\n", __func__, (int)ret);
		return ret;
	}

	mutex_lock(&drvdata->lock);
	drvdata->suspend_power = val;
	mutex_unlock(&drvdata->lock);

	pm_runtime_mark_last_busy(&drvdata->client->dev);
	pm_runtime_put_autosuspend(&drvdata->client->dev);

	return count;
}

static DEVICE_ATTR_RW(suspend_power);

/**
 * debug_show() - Show current debug flag via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the debug flag.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t debug_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 debug;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	mutex_lock(&drvdata->lock);
	debug = drvdata->debug;
	mutex_unlock(&drvdata->lock);

	return scnprintf(buf, PAGE_SIZE, "%u\n", debug);
}

/**
 * debug_store() - Set the debug flag via sysfs.
 * @dev:   Device associated with the input interface.
 * @attr:  Device attribute (unused).
 * @buf:   Input buffer containing the desired debug flag.
 * @count: Length of @buf.
 *
 * Accepted values:
 *   0 = Debug off
 *   1 = Dump ranging raw data for debug
 *   2 = Dump ranging raw data and print hex to kernel log
 *   others reserved for future use
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t debug_store(struct device *dev, struct device_attribute *attr, const char *buf,
			   size_t count)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	u32 val;
	long ret;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	ret = kstrtouint(buf, 10, &val);
	if (ret) {
		dev_err(dev, "%s: invalid debug syntax\n", __func__);
		return ret;
	}

	mutex_lock(&drvdata->lock);
	switch (val) {
	case 0:
		kfree(drvdata->dev.psample_ring);
		drvdata->dev.psample_ring = NULL;
		break;
	case 1:
	case 2:
		if (!drvdata->dev.psample_ring) {
			drvdata->dev.psample_ring =
				kzalloc(sizeof(struct vl53lb_debug_sample_ring), GFP_KERNEL);
			if (!drvdata->dev.psample_ring) {
				mutex_unlock(&drvdata->lock);
				return -ENOMEM;
			}
		}
		break;
	default:
		/* future debug modes: currently no extra resource required */
		kfree(drvdata->dev.psample_ring);
		drvdata->dev.psample_ring = NULL;
		break;
	}
	drvdata->debug = (u8)val;
	drvdata->dev.is_print_raw_data = (val == 2) ? 1 : 0;
	mutex_unlock(&drvdata->lock);

	return count;
}

static DEVICE_ATTR_RW(debug);

/**
 * sensor_test_version_show() - Show the sensor test program FMT version via sysfs.
 * @dev:  Device associated with the input interface.
 * @attr: Device attribute (unused).
 * @buf:  Output buffer to store the test version string.
 *
 * Returns: number of bytes written on success, negative errno on failure.
 */
static ssize_t sensor_test_version_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	(void)attr;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	return scnprintf(buf, PAGE_SIZE, "0x%08x\n", drvdata->test_version);
}

static DEVICE_ATTR_RO(sensor_test_version);

static struct attribute *vl53lb_attributes[] = { &dev_attr_sensor_uid.attr,
						 &dev_attr_polling_time.attr,
						 &dev_attr_enable_ps_sensor.attr,
						 &dev_attr_range_mode.attr,
						 &dev_attr_distance_mode.attr,
						 &dev_attr_range_timing.attr,
						 &dev_attr_set_delay_ms.attr,
						 &dev_attr_do_flush.attr,
						 &dev_attr_init.attr,
						 &dev_attr_suspend_power.attr,
						 &dev_attr_debug.attr,
						 &dev_attr_sensor_test_version.attr,
						 NULL };

/**
 * vl53lb_read_xtalk_data() - Read xtalk data from sysfs bin file.
 * @filp:  File pointer (unused).
 * @kobj:  Kernel object associated with the device.
 * @attr:  Binary attribute descriptor (unused).
 * @buf:   User buffer to copy the xtalk data into.
 * @off:   Read offset within the vt53lb_xtalk_data_t structure.
 * @count: Requested number of bytes to read.
 *
 * This is the ->read() handler for the "xtalk_data" bin_attribute.
 * Partial reads are supported.
 *
 * Returns: number of bytes copied on success, negative errno on failure.
 */
static ssize_t vl53lb_read_xtalk_data(struct file *filp, struct kobject *kobj,
				      const struct bin_attribute *attr, char *buf, loff_t off,
				      size_t count)
{
	(void)filp;
	(void)attr;
	int i;
	struct device *dev = container_of(kobj, struct device, kobj);
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	struct vl53lb_xtalk_data xtalk_data = { 0 };

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	dev_dbg(dev, "%s: off = %lld / count = %zu", __func__, off, count);
	if (off < 0 || off >= sizeof(struct vl53lb_xtalk_data)) {
		dev_err(dev, "%s: invalid syntax\n", __func__);
		return -EINVAL;
	}

	mutex_lock(&drvdata->lock);
	memcpy(xtalk_data.cal_buf, drvdata->dev.xtalk_data, 3 * VL53LB_DEF__XC1_CAL_DATA_BUF_SZ);
	for (i = 0; i < 3; i++)
		xtalk_data.is_xtalk[i] = drvdata->dev.is_xtalk[i];

	mutex_unlock(&drvdata->lock);

	if (off + count > sizeof(struct vl53lb_xtalk_data))
		count = sizeof(struct vl53lb_xtalk_data) - off;
	memcpy(buf, (char *)&xtalk_data + off, count);

	return count;
}

/**
 * vl53lb_write_xtalk_data() - Write xtalk data via sysfs bin file.
 * @filp:  File pointer (unused).
 * @kobj:  Kernel object associated with the device.
 * @attr:  Binary attribute descriptor (unused).
 * @buf:   User buffer containing the new xtalk data.
 * @off:   Write offset, must be 0 for a full-blob update.
 * @count: Number of bytes provided in @buf.
 *
 * This is the ->write() handler for the "xtalk_data" bin_attribute.
 * It expects a single, full write of exactly sizeof(struct vl53lb_xtalk_data)
 * bytes starting at offset 0.
 *
 * Returns: number of bytes consumed on success, negative errno on failure.
 */
static ssize_t vl53lb_write_xtalk_data(struct file *filp, struct kobject *kobj,
				       const struct bin_attribute *attr, char *buf, loff_t off,
				       size_t count)
{
	(void)filp;
	(void)attr;
	struct device *dev = container_of(kobj, struct device, kobj);
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);
	long ret;
	struct vl53lb_xtalk_data *xtalk_data = (struct vl53lb_xtalk_data *)buf;

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}
	dev_dbg(dev, "%s: off = %lld / count = %zu", __func__, off, count);
	if (off != 0 || count != sizeof(struct vl53lb_xtalk_data)) {
		dev_err(dev, "%s: invalid syntax\n", __func__);
		return -EINVAL;
	}

	mutex_lock(&drvdata->lock);
	ret = vl53lb_set_xtalk(drvdata, xtalk_data);
	mutex_unlock(&drvdata->lock);

	if (ret) {
		dev_err(dev, "%s: failed to set xtalk data, ret=%ld\n", __func__, ret);
		return ret;
	}

	return count;
}

static struct bin_attribute vl53lb_xtalk_data_attr = {
	.attr = {
			.name = "xtalk_data",
			.mode = 0644,
		},
	.size = sizeof(struct vl53lb_xtalk_data),
	.read = vl53lb_read_xtalk_data,
	.write = vl53lb_write_xtalk_data,
};

static const struct bin_attribute *const vl53lb_bin_attrs[] = {
	&vl53lb_xtalk_data_attr,
	NULL,
};

static const struct attribute_group vl53lb_attr_group = {
	.attrs = vl53lb_attributes,
	.bin_attrs = vl53lb_bin_attrs,
};

static const struct attribute_group *vl53lb_attr_groups[] = { &vl53lb_attr_group, NULL };

/**
 * vl53lb_log_api_error() - Decode and log a VL53LB API/core error.
 * @drvdata: Valid driver private data for the target device.
 * @func: Caller function name, typically __func__.
 * @desc: Short description of the failed operation.
 * @err:  Encoded VL53LB error value.
 *
 * No message is printed when @err is 0 or when mandatory string parameters
 * are NULL.
 */
static void vl53lb_log_api_error(struct vl53lb_drvdata *drvdata, const char *func, const char *desc,
				 VL53LB_Error err)
{
	u32 error = (u32)err;

	if ((error == 0U) || (func == NULL) || (desc == NULL))
		return;
	if ((error >> 31U) == 0U)
		vl53lb_err(drvdata, "%s: %s: core line=%u error=%u\n", func, desc, error & 0xFFFFU,
			   (error >> 16U) & 0xFFU);
	else
		vl53lb_err(drvdata, "%s: %s: hap module=%u function=%u error=%u value=%u\n", func,
			   desc, (error >> 24U) & 0x7FU, (error >> 16U) & 0xFFU,
			   (error >> 8U) & 0xFFU, error & 0xFFU);
}

/**
 * vl53lb_handle_resume_reinit() - Handle sensor re-initialization after resume.
 * @drvdata: Driver private data.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_handle_resume_reinit(struct vl53lb_drvdata *drvdata)
{
	VL53LB_Error status = VL53LB_ERR_NONE;

	if (drvdata->resume_reinit) {
		vl53lb_info(drvdata, "%s: VL53LB_SensorInit(%u)\n", __func__,
			    drvdata->dev.init_param.start_stop_use_gpio_not_reg);
		status = VL53LB_SensorInit(&drvdata->dev);
		if (status) {
			vl53lb_log_api_error(drvdata, __func__, "VL53LB_SensorInit", status);
			return -EIO;
		}
		drvdata->resume_reinit = false;
	}
	return 0;
}

/**
 * vl53lb_get_param() - Handle IOCTL to get driver parameters.
 * @drvdata: Driver private data.
 * @param:   Pointer to a struct vl53lb_param.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_get_param(struct vl53lb_drvdata *drvdata, struct vl53lb_param *param)
{
	long ret = 0;

	mutex_lock(&drvdata->lock);
	switch (param->id) {
	case RANGE_MODE:
		param->u.range_mode = drvdata->range_mode;
		vl53lb_info(drvdata, "%s: get range_mode [%u]\n", __func__, param->u.range_mode);
		break;
	case DISTANCE_MODE:
		param->u.distance_mode = drvdata->distance_mode;
		vl53lb_info(drvdata, "%s: get distance_mode [%u]\n", __func__,
			    param->u.distance_mode);
		break;
	case RANGE_TIMING:
		param->u.range_timing = drvdata->range_timing;
		vl53lb_info(drvdata, "%s: get range_timing [%uus, %uHz]\n", __func__,
			    param->u.range_timing.integration_time_us,
			    param->u.range_timing.range_rate_hz);
		break;
	case DETECTION_THD:
		param->u.detection_thd.enable = drvdata->threshold.notification_mode;
		param->u.detection_thd.distance_mode = drvdata->threshold.threshold_distance_mode;
		param->u.detection_thd.distance_select =
			drvdata->threshold.threshold_distance_select;
		param->u.detection_thd.pk_rate_mode = drvdata->threshold.threshold_pk_rate_mode;
		param->u.detection_thd.distance_low_mm =
			drvdata->threshold.threshold_distance_lower >> 2;
		param->u.detection_thd.distance_high_mm =
			drvdata->threshold.threshold_distance_upper >> 2;
		param->u.detection_thd.pk_rate_low = drvdata->threshold.threshold_pk_rate_lower;
		param->u.detection_thd.pk_rate_high = drvdata->threshold.threshold_pk_rate_upper;
		param->u.detection_thd.snr_threshold =
			drvdata->threshold.threshold_snr_confidence_threshold;
		param->u.detection_thd.notify_no_target = drvdata->threshold.threshold_no_distance;
		vl53lb_info(
			drvdata, "%s: get detection thd [%u, %u, %u, %u, %u, %u, %u, %u, %u, %u]\n",
			__func__, param->u.detection_thd.enable,
			param->u.detection_thd.distance_mode,
			param->u.detection_thd.distance_select, param->u.detection_thd.pk_rate_mode,
			param->u.detection_thd.distance_low_mm,
			param->u.detection_thd.distance_high_mm, param->u.detection_thd.pk_rate_low,
			param->u.detection_thd.pk_rate_high, param->u.detection_thd.snr_threshold,
			param->u.detection_thd.notify_no_target);
		break;
	default:
		ret = -EPERM;
		vl53lb_err(drvdata, "%s: wrong input param id %d\n", __func__, param->id);
	}
	mutex_unlock(&drvdata->lock);

	return ret;
}

/**
 * vl53lb_update_param() - Update in-memory driver parameters.
 * @drvdata: Driver private data.
 * @param:   Pointer to a struct vl53lb_param.
 *
 * Updates the in-memory configuration (range mode, distance mode, timing,
 * detection threshold) without touching the hardware or restarting ranging.
 * Hardware reconfiguration, if needed, is handled by vl53lb_set_param().
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_update_param(struct vl53lb_drvdata *drvdata, struct vl53lb_param *param)
{
	long ret = 0;

	switch (param->id) {
	case RANGE_MODE:
		if (param->u.range_mode <= VL53LB_RANGING_MODE_AUTONOMOUS) {
			drvdata->range_mode = (u8)param->u.range_mode;
			vl53lb_info(drvdata, "%s: set range_mode [%u]\n", __func__,
				    param->u.range_mode);
		} else {
			ret = -EINVAL;
			vl53lb_err(drvdata, "%s: range_mode [%u] is invalid.\n", __func__,
				   param->u.range_mode);
		}
		break;
	case DISTANCE_MODE:
		if (param->u.distance_mode <= VL53LB_DISTANCE_MODE__LONG) {
			drvdata->distance_mode = (u8)param->u.distance_mode;
			vl53lb_info(drvdata, "%s: set distance_mode [%u]\n", __func__,
				    param->u.distance_mode);
		} else {
			ret = -EINVAL;
			vl53lb_err(drvdata, "%s: distance_mode [%u] is invalid.\n", __func__,
				   param->u.distance_mode);
		}
		break;
	case RANGE_TIMING:
		if (param->u.range_timing.range_rate_hz >= VL53LB_RANGE_RATE_MIN_HZ &&
		    param->u.range_timing.range_rate_hz <= VL53LB_RANGE_RATE_MAX_HZ &&
		    param->u.range_timing.integration_time_us >= VL53LB_INTEGRATION_MIN_US &&
		    param->u.range_timing.integration_time_us <=
			    1000000 / param->u.range_timing.range_rate_hz) {
			drvdata->range_timing = param->u.range_timing;
			vl53lb_info(drvdata, "%s: set range_timing [%uus, %uHz]\n", __func__,
				    param->u.range_timing.integration_time_us,
				    param->u.range_timing.range_rate_hz);
		} else {
			ret = -EINVAL;
			vl53lb_err(drvdata, "%s: range_timing [%uus, %uHz] is invalid.\n", __func__,
				   param->u.range_timing.integration_time_us,
				   param->u.range_timing.range_rate_hz);
		}
		break;
	case DETECTION_THD:
		if (param->u.detection_thd.enable <= 1 &&
		    param->u.detection_thd.distance_mode <= VL53LB_NO_TARGET &&
		    param->u.detection_thd.distance_select <= 1 &&
		    param->u.detection_thd.pk_rate_mode <= VL53LB_NO_TARGET &&
		    param->u.detection_thd.distance_low_mm <=
			    param->u.detection_thd.distance_high_mm &&
		    param->u.detection_thd.pk_rate_low <= param->u.detection_thd.pk_rate_high &&
		    param->u.detection_thd.notify_no_target <= 1) {
			memset(&drvdata->threshold, 0, sizeof(drvdata->threshold));
			drvdata->threshold.notification_mode = param->u.detection_thd.enable;
			drvdata->threshold.threshold_distance_mode =
				param->u.detection_thd.distance_mode;
			drvdata->threshold.threshold_distance_select =
				param->u.detection_thd.distance_select;
			drvdata->threshold.threshold_pk_rate_mode =
				param->u.detection_thd.pk_rate_mode;
			drvdata->threshold.threshold_distance_upper =
				param->u.detection_thd.distance_high_mm << 2;
			drvdata->threshold.threshold_distance_lower =
				param->u.detection_thd.distance_low_mm << 2;
			drvdata->threshold.threshold_pk_rate_lower =
				param->u.detection_thd.pk_rate_low;
			drvdata->threshold.threshold_pk_rate_upper =
				param->u.detection_thd.pk_rate_high;
			drvdata->threshold.threshold_snr_confidence_threshold =
				param->u.detection_thd.snr_threshold;
			drvdata->threshold.threshold_no_distance =
				(uint8_t)param->u.detection_thd.notify_no_target;
			vl53lb_info(
				drvdata,
				"%s: set detection thd [%u, %u, %u, %u, %u, %u, %u, %u, %u, %u]\n",
				__func__, param->u.detection_thd.enable,
				param->u.detection_thd.distance_mode,
				param->u.detection_thd.distance_select,
				param->u.detection_thd.pk_rate_mode,
				param->u.detection_thd.distance_low_mm,
				param->u.detection_thd.distance_high_mm,
				param->u.detection_thd.pk_rate_low,
				param->u.detection_thd.pk_rate_high,
				param->u.detection_thd.snr_threshold,
				param->u.detection_thd.notify_no_target);
		} else {
			ret = -EINVAL;
			vl53lb_err(drvdata,
				   "%s: thd [%u, %u, %u, %u, %u, %u, %u, %u, %u, %u] is invalid.\n",
				   __func__, param->u.detection_thd.enable,
				   param->u.detection_thd.distance_mode,
				   param->u.detection_thd.distance_select,
				   param->u.detection_thd.pk_rate_mode,
				   param->u.detection_thd.distance_low_mm,
				   param->u.detection_thd.distance_high_mm,
				   param->u.detection_thd.pk_rate_low,
				   param->u.detection_thd.pk_rate_high,
				   param->u.detection_thd.snr_threshold,
				   param->u.detection_thd.notify_no_target);
		}
		break;
	default:
		ret = -EINVAL;
		vl53lb_err(drvdata, "%s: wrong input param id %d\n", __func__, param->id);
	}
	return ret;
}

/**
 * vl53lb_get_enabled() - Get whether ranging is currently enabled.
 * @drvdata: Driver private data.
 *
 * Returns: u32 (0 = disabled, 1 = enabled).
 */
static u32 vl53lb_get_enabled(struct vl53lb_drvdata *drvdata)
{
	u32 enabled;

	mutex_lock(&drvdata->lock);
	enabled = drvdata->sensor_state == RANGING_STATE ? 1 : 0;
	mutex_unlock(&drvdata->lock);
	return enabled;
}

/**
 * vl53lb_reset() - Reset the sensor using XSHUT GPIO if available.
 * @drvdata: Driver private data.
 *
 * If the XSHUT GPIO is defined, toggles it to reset the sensor and
 * re-initializes the device. If not defined, logs an error.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static int vl53lb_reset(struct vl53lb_drvdata *drvdata)
{
	VL53LB_Error status;

	if (!drvdata->gpio_xshut) {
		vl53lb_err(drvdata, "%s: no xshut gpio for reset\n", __func__);
		return -ENODEV;
	}
	gpiod_set_value_cansleep(drvdata->gpio_xshut, 0);
#ifdef MOT_DRV_TOF
	usleep_range(3000, 4000);
#else
	usleep_range(500, 600);
#endif
	gpiod_set_value_cansleep(drvdata->gpio_xshut, 1);
#ifdef MOT_DRV_TOF
	usleep_range(3000, 4000);
#else
	usleep_range(500, 600);
#endif
	status = VL53LB_SensorInit(&drvdata->dev);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_SensorInit", status);
		return -EFAULT;
	}
	vl53lb_info(drvdata, "%s: reset sensor\n", __func__);
	return 0;
}

/**
 * vl53lb_start() - Start ranging on the sensor.
 * @drvdata: Driver private data.
 *
 * Configures the sensor with current range configuration and starts ranging.
 * If threshold detection is enabled, the thresholds are programmed as well.
 *
 * Returns: 0 on success, negative errno on failure.
 *
 * Note: Must be called with drvdata->lock held if used concurrently.
 */
static long vl53lb_start(struct vl53lb_drvdata *drvdata)
{
	VL53LB_Error status;
	struct vl53lb_range_config range_config = { drvdata->range_mode, drvdata->distance_mode,
						    (uint16_t)drvdata->range_timing.range_rate_hz,
						    drvdata->range_timing.integration_time_us, 0 };

	if (drvdata->shutting_down)
		return -ESHUTDOWN;

	if (drvdata->sensor_state != RANGING_STATE) {
		vl53lb_info(drvdata, "%s: set range config [%u, %u, %uus, %uHz]\n", __func__,
			    (unsigned int)drvdata->range_mode, (unsigned int)drvdata->distance_mode,
			    drvdata->range_timing.integration_time_us,
			    drvdata->range_timing.range_rate_hz);
		status = VL53LB_SetRangeConfig(&drvdata->dev, &range_config);
		if (status) {
			vl53lb_log_api_error(drvdata, __func__, "VL53LB_SetRangeConfig", status);
			return -EFAULT;
		}

		status = VL53LB_SetDetectionThresholds(&drvdata->dev, &drvdata->threshold);
		if (status) {
			vl53lb_log_api_error(drvdata, __func__, "VL53LB_SetDetectionThresholds",
					     status);
			return -EFAULT;
		}

		vl53lb_info(drvdata, "%s: start ranging\n", __func__);
		status = VL53LB_StartRanging(&drvdata->dev);
		if (status) {
			vl53lb_log_api_error(drvdata, __func__, "VL53LB_StartRanging", status);
			return -EFAULT;
		}
#ifdef MOT_DRV_TOF
		drvdata->dev.print_raw_data_count = 0;
#endif //MOT_DRV_TOF
		if (drvdata->polling_time) {
			schedule_delayed_work(&drvdata->dwork,
					      msecs_to_jiffies(drvdata->polling_time));
		}
		drvdata->sensor_state = RANGING_STATE;
	} else {
		vl53lb_info(drvdata, "%s: already start ranging\n", __func__);
	}
	return 0;
}

/**
 * vl53lb_stop() - Stop ranging on the sensor (core only, no cancel).
 * @drvdata: Driver private data.
 *
 * Stops the sensor via VL53LB_StopRanging and sets the STOP_STATE.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_stop(struct vl53lb_drvdata *drvdata)
{
	VL53LB_Error status;
	int ret = 0;

	if (drvdata->sensor_state != RANGING_STATE) {
		vl53lb_info(drvdata, "%s: already stop ranging\n", __func__);
		return 0;
	}

	vl53lb_info(drvdata, "%s: stop ranging\n", __func__);
	drvdata->sensor_state = STOP_STATE;
	status = VL53LB_StopRanging(&drvdata->dev);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_StopRanging", status);
		if (VL53LB_ErrorGetCoreCode(status) == VL53LB_ERROR_NEED_FOR_XSHUT_RESET)
			ret = vl53lb_reset(drvdata);
		else
			return -EFAULT;
	}
	vl53lb_insert_flush_events(drvdata);
	return ret;
}

/**
 * vl53lb_set_enable() - Enable or disable ranging.
 * @drvdata: Driver private data.
 * @enable:  0 to stop ranging, non-zero to start ranging.
 *
 * Starts or stops ranging under the driver lock. When disabling and if
 * ranging was previously active, any pending delayed work is cancelled
 * outside the lock.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_set_enable(struct vl53lb_drvdata *drvdata, u32 enable)
{
	long ret = 0;
	enum vl53lb_state sensor_state = STOP_STATE;
	bool drop_pm_ref = false;

	if (enable) {
		ret = pm_runtime_resume_and_get(&drvdata->client->dev);
		if (ret < 0) {
			vl53lb_err(drvdata, "%s: pm resume failed: %d\n", __func__, (int)ret);
			return ret;
		}
	}

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down)
		ret = -ESHUTDOWN;
	else {
		sensor_state = drvdata->sensor_state;
		if (enable) {
			if (sensor_state == RANGING_STATE) {
				vl53lb_info(drvdata, "%s: already start ranging\n", __func__);
				drop_pm_ref = true;
			} else {
				ret = vl53lb_handle_resume_reinit(drvdata);
				if (!ret)
					ret = vl53lb_start(drvdata);
			}
		} else
			ret = vl53lb_stop(drvdata);
	}
	mutex_unlock(&drvdata->lock);

	if (enable && drop_pm_ref)
		pm_runtime_put_noidle(&drvdata->client->dev);

	if (ret) {
		vl53lb_err(drvdata, "%s: failed to set enable=%u, ret=%ld\n", __func__, enable,
			   ret);
		if (enable)
			pm_runtime_put_noidle(&drvdata->client->dev);
		return ret;
	}
	if (!enable && sensor_state == RANGING_STATE) {
		cancel_delayed_work_sync(&drvdata->dwork);
		pm_runtime_mark_last_busy(&drvdata->client->dev);
		pm_runtime_put_autosuspend(&drvdata->client->dev);
	}
	return ret;
}

/**
 * vl53lb_set_param() - Set driver parameters and restart ranging if needed.
 * @drvdata: Driver private data.
 * @param:   Pointer to a struct vl53lb_param.
 *
 * Updates the range configure. If the device is currently ranging and the update
 * succeeds, the function stops ranging, cancels pending work, and restarts
 * ranging so that the new configuration takes effect.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_set_param(struct vl53lb_drvdata *drvdata, struct vl53lb_param *param)
{
	long ret;
	enum vl53lb_state sensor_state;

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return -ESHUTDOWN;
	}
	sensor_state = drvdata->sensor_state;
	ret = vl53lb_update_param(drvdata, param);
	if (!ret && sensor_state == RANGING_STATE)
		ret = vl53lb_stop(drvdata);
	mutex_unlock(&drvdata->lock);

	if (!ret && sensor_state == RANGING_STATE)
		cancel_delayed_work_sync(&drvdata->dwork);

	mutex_lock(&drvdata->lock);
	if (!ret && sensor_state == RANGING_STATE)
		ret = vl53lb_start(drvdata);
	mutex_unlock(&drvdata->lock);
	return ret;
}

/**
 * vl53lb_set_delay() - Configure VL53LB measurement interval from IOCTL.
 * @drvdata: Driver private data.
 * @delay_ms: u32 delay in milliseconds.
 *
 * It sets the sensor's measurement interval (range_rate_hz) based
 * on the requested @delay_ms, without changing the driver's polling_time
 * sysfs attribute. It is intended to back Android Sensor HAL setDelay/
 * batch semantics, where @delay_ms represents the desired sampling
 * interval of the VL53LB device in milliseconds.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_set_delay(struct vl53lb_drvdata *drvdata, u32 delay_ms)
{
	u32 integration_ms;
	long ret = 0;

	if (delay_ms == 0) {
		vl53lb_err(drvdata, "%s: delay_ms must be non-zero\n", __func__);
		return -EINVAL;
	}

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return -ESHUTDOWN;
	}

	/* Ensure delay is not smaller than the integration time (ceil(us/1000)) */
	integration_ms = drvdata->range_timing.integration_time_us / 1000;
	if (integration_ms * 1000 < drvdata->range_timing.integration_time_us)
		integration_ms++;

	if (delay_ms < integration_ms) {
		mutex_unlock(&drvdata->lock);
		vl53lb_err(drvdata,
			   "%s: invalid delay_ms %u, expected value >= integration_ms %u\n",
			   __func__, delay_ms, integration_ms);
		return -EINVAL;
	}

	/*
	 * Derive new range_rate_hz from requested delay.
	 * Clamp to [VL53LB_RANGE_RATE_MIN_HZ, VL53LB_RANGE_RATE_MAX_HZ]
	 * to match device capabilities.
	 */
	drvdata->range_timing.range_rate_hz = 1000 / delay_ms;
	if (drvdata->range_timing.range_rate_hz < VL53LB_RANGE_RATE_MIN_HZ)
		drvdata->range_timing.range_rate_hz = VL53LB_RANGE_RATE_MIN_HZ;
	if (drvdata->range_timing.range_rate_hz > VL53LB_RANGE_RATE_MAX_HZ)
		drvdata->range_timing.range_rate_hz = VL53LB_RANGE_RATE_MAX_HZ;

	if (drvdata->sensor_state == RANGING_STATE) {
		ret = vl53lb_stop(drvdata);
		mutex_unlock(&drvdata->lock);
		if (ret) {
			vl53lb_err(drvdata, "%s: failed to stop ranging, ret=%ld\n", __func__, ret);
			return ret;
		}
		cancel_delayed_work_sync(&drvdata->dwork);
		mutex_lock(&drvdata->lock);
		ret = vl53lb_start(drvdata);
		if (ret) {
			mutex_unlock(&drvdata->lock);
			vl53lb_err(drvdata, "%s: failed to restart ranging, ret=%ld\n", __func__,
				   ret);
			return ret;
		}
	}
	vl53lb_info(drvdata, "%s: delay_ms=%u, range_rate_hz=%u\n", __func__, delay_ms,
		    drvdata->range_timing.range_rate_hz);
	mutex_unlock(&drvdata->lock);

	return 0;
}

/**
 * vl53lb_set_xtalk() - Apply xtalk data to device context.
 * @drvdata: Driver private data.
 * @xtalk_data: Pointer to a struct vl53lb_xtalk_data.
 *
 * Updates internal xtalk calibration buffers and derived xtalk values
 * for each distance mode where calibration is marked as valid.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_set_xtalk(struct vl53lb_drvdata *drvdata, struct vl53lb_xtalk_data *xtalk_data)
{
	VL53LB_Error status;
	int i;
	struct vl53lb_xc1_algo *xc1_dev = &drvdata->dev.cal.cal_data;

	memcpy(drvdata->dev.xtalk_data, xtalk_data->cal_buf, 3 * VL53LB_DEF__XC1_CAL_DATA_BUF_SZ);
	for (i = 0; i < 3; i++) {
		drvdata->dev.is_xtalk[i] = xtalk_data->is_xtalk[i];
		if (xtalk_data->is_xtalk[i]) {
			status = VL53LB_DecodeXtalkBuf(&drvdata->dev, xtalk_data->cal_buf[i], NULL);
			if (status != VL53LB_ERR_NONE) {
				vl53lb_log_api_error(drvdata, __func__, "VL53LB_DecodeXtalkBuf",
						     status);
				return -EFAULT;
			}
			drvdata->dev.xtalk_value[i] =
				(u32)((xc1_dev->xr_cal.mcps_per_spad_default * 1000000ULL) >>
				      xc1_dev->xr_cal.mcps_frac_bits);

			vl53lb_info(drvdata, "xtalk[%d]: %u.%03u\n", i,
				    drvdata->dev.xtalk_value[i] / 1000,
				    drvdata->dev.xtalk_value[i] % 1000);
			vl53lb_dbg(drvdata, "xtalk rate[%d]:%u,%u,%u,%u,%d\n", i,
				   xc1_dev->xr_cal.mcps_per_spad_max,
				   xc1_dev->xr_cal.mcps_per_spad_min,
				   xc1_dev->xr_cal.mcps_per_spad_default,
				   xc1_dev->xr_cal.mcps_frac_bits,
				   xc1_dev->xr_cal.silicon_temp_degc);
			vl53lb_dbg(drvdata, "xtalk shape[%d]:%u,%u,%u,%u,%u,%u,%u,%u\n", i,
				   xc1_dev->xs_cal.lut_data[0], xc1_dev->xs_cal.lut_data[1],
				   xc1_dev->xs_cal.lut_data[2], xc1_dev->xs_cal.lut_data[3],
				   xc1_dev->xs_cal.lut_data[4], xc1_dev->xs_cal.lut_data[5],
				   xc1_dev->xs_cal.lut_data[6], xc1_dev->xs_cal.lut_data[7]);
			vl53lb_dbg(drvdata, "            %u,%u,%u,%u,%u,%u\n",
				   xc1_dev->xs_cal.leaky_init[0], xc1_dev->xs_cal.leaky_init[1],
				   xc1_dev->xs_cal.leaky_coeff[0], xc1_dev->xs_cal.leaky_coeff[1],
				   xc1_dev->xs_cal.lut_size, xc1_dev->xs_cal.lut_median_bin);
		}
	}
	return 0;
}

/**
 * vl53lb_cali_xtalk() - Run crosstalk calibration from user request.
 * @drvdata: Driver private data.
 * @param:   Pointer to struct vl53lb_xtalk_cali.
 *
 * This function assumes ranging has already been stopped and any
 * pending work has been cancelled by the caller. It then disables
 * the device IRQ, runs the crosstalk calibration, encodes the
 * calibration data into user-provided buffers and finally re-enables
 * the IRQ.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_cali_xtalk(struct vl53lb_drvdata *drvdata, struct vl53lb_xtalk_cali *param)
{
	VL53LB_Error status;

	if (drvdata->shutting_down)
		return -ESHUTDOWN;

	if (drvdata->irq >= 0)
		disable_irq_nosync(drvdata->irq);

	status = VL53LB_CalibrateXtalk(&drvdata->dev, param->in_distance_mode, param->out_char_buf,
				       sizeof(param->out_char_buf));
	if (status != 0) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_CalibrateXtalk", status);
		if (drvdata->irq >= 0)
			enable_irq(drvdata->irq);
		return -EIO;
	}
	drvdata->resume_reinit = false;
	memcpy(param->out_cal_buf, &drvdata->dev.xtalk_data[param->in_distance_mode][0],
	       VL53LB_DEF__XC1_CAL_DATA_BUF_SZ);
	param->out_xtalk_value = drvdata->dev.xtalk_value[param->in_distance_mode];
	vl53lb_info(drvdata, "%s: xtalk calibration: [%d] xtalk=%dcps\n", __func__,
		    param->in_distance_mode, param->out_xtalk_value);

	if (drvdata->irq >= 0)
		enable_irq(drvdata->irq);
	return 0;
}

/**
 * vl53lb_init_sensor() - Initialize the VL53LB core device.
 * @drvdata: Driver private data.
 * @use_gpio2: Select start/stop trigger source:
 *             0 = use internal register control,
 *             1 = use GPIO2 as start/stop control.
 *
 * Configures the start/stop control source (GPIO vs register) and calls
 * VL53LB_SensorInit().
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_init_sensor(struct vl53lb_drvdata *drvdata, u32 use_gpio2)
{
	long ret = 0;
	VL53LB_Error status;

	ret = pm_runtime_resume_and_get(&drvdata->client->dev);
	if (ret < 0) {
		vl53lb_err(drvdata, "%s: pm resume failed: %d\n", __func__, (int)ret);
		return ret;
	}

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		pm_runtime_put_noidle(&drvdata->client->dev);
		return -ESHUTDOWN;
	}
	if (drvdata->sensor_state == RANGING_STATE) {
		vl53lb_err(drvdata, "%s: please stop ranging first\n", __func__);
		ret = -EFAULT;
	} else {
		drvdata->dev.init_param.start_stop_use_gpio_not_reg = (uint8_t)use_gpio2;
		vl53lb_info(drvdata, "%s: init use_gpio2=%d\n", __func__,
			    drvdata->dev.init_param.start_stop_use_gpio_not_reg);
		status = VL53LB_SensorInit(&drvdata->dev);
		if (!status) {
			drvdata->sensor_state = INIT_STATE;
			drvdata->resume_reinit = false;
		} else {
			vl53lb_log_api_error(drvdata, __func__, "VL53LB_SensorInit", status);
			ret = -EIO;
		}
	}
	mutex_unlock(&drvdata->lock);

	pm_runtime_mark_last_busy(&drvdata->client->dev);
	pm_runtime_put_autosuspend(&drvdata->client->dev);
	return ret;
}

/**
 * vl53lb_insert_flush_events() - Emit pending flush events to input subsystem.
 * @drvdata: Driver private data.
 *
 * This function is typically invoked after a
 * range result has been processed or after ranging is stopped.
 *
 */
static void vl53lb_insert_flush_events(struct vl53lb_drvdata *drvdata)
{
	struct input_dev *input = drvdata->input;

	while (drvdata->flush_todo) {
		drvdata->flush_count++;
		input_report_abs(input, ABS_FLUSH, drvdata->flush_count);
		input_sync(input);
		vl53lb_dbg(drvdata, "Sensor HAL Flush Count = %u\n", drvdata->flush_count);
		drvdata->flush_todo--;
	}
}

/**
 * vl53lb_flush() - Queue a flush request from upper layers.
 * @drvdata: Driver private data.
 *
 * Increments @flush_todo under the driver lock. If the sensor is not
 * currently ranging, flush events are emitted immediately via
 * vl53lb_insert_flush_events(); otherwise they will be sent as soon as
 * the next data-ready processing completes.
 */
static void vl53lb_flush(struct vl53lb_drvdata *drvdata)
{
	mutex_lock(&drvdata->lock);
	drvdata->flush_todo++;
	if (drvdata->sensor_state != RANGING_STATE)
		vl53lb_insert_flush_events(drvdata);
	mutex_unlock(&drvdata->lock);
}

/**
 * vl53lb_get_result() - Block until next measurement and copy result.
 * @drvdata: Driver private data.
 * @range_data: Pointer to struct vl53lb_range_data.
 *
 * Waits on completion signaled by vl53lb_data_process(), then copies
 * the cached range result to caller buffer.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_get_result(struct vl53lb_drvdata *drvdata, struct vl53lb_range_data *range_data)
{
	int ret;

	reinit_completion(&drvdata->completion);

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return -ESHUTDOWN;
	}
	mutex_unlock(&drvdata->lock);

	ret = wait_for_completion_interruptible(&drvdata->completion);
	if (ret != 0) {
		vl53lb_err(drvdata, "%s: the function is interrupted\n", __func__);
		return -ERESTARTSYS;
	}

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return -ESHUTDOWN;
	}
	*range_data = drvdata->range_data;
	mutex_unlock(&drvdata->lock);
	return 0;
}

/**
 * vl53lb_ioctl() - Main IOCTL entry point for /dev/vl53lb*.
 * @file: File handle from user space.
 * @cmd:  IOCTL command (see vl53lb.h).
 * @arg:  User-space argument pointer.
 *
 * Dispatches IOCTLs to sensor init, ranging control, parameter get/set,
 * crosstalk calibration, delay configuration, etc.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static long vl53lb_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	long ret = 0;
	struct vl53lb_drvdata *drvdata;
	void __user *argp = (void __user *)arg;

	if (!file || !file->private_data)
		return -ENODEV;

	drvdata = container_of(file->private_data, struct vl53lb_drvdata, misc);

	vl53lb_dbg(drvdata, "%s : cmd = %u\n", __func__, cmd);
	switch (cmd) {
	case IOCTL_SENSOR_INIT: {
		u32 use_gpio2;

		if (copy_from_user(&use_gpio2, argp, sizeof(use_gpio2))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			return -EFAULT;
		}
		ret = vl53lb_init_sensor(drvdata, use_gpio2);
		break;
	}
	case IOCTL_RANGING: {
		u32 enable;

		if (copy_from_user(&enable, argp, sizeof(enable))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			ret = -EFAULT;
			break;
		}
		ret = vl53lb_set_enable(drvdata, enable);
		break;
	}
	case IOCTL_GET_RESULT: {
		struct vl53lb_range_data range_data;

		ret = vl53lb_get_result(drvdata, &range_data);
		if (ret == 0) {
			if (copy_to_user(argp, &range_data, sizeof(range_data))) {
				vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
				return -EFAULT;
			}
		}
		break;
	}
	case IOCTL_GET_PARAM: {
		struct vl53lb_param param = { 0 };

		if (copy_from_user(&param, argp, sizeof(param))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			return -EFAULT;
		}
		ret = vl53lb_get_param(drvdata, &param);
		if (ret == 0) {
			if (copy_to_user(argp, &param, sizeof(param))) {
				vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
				return -EFAULT;
			}
		}
		break;
	}
	case IOCTL_SET_PARAM: {
		struct vl53lb_param param = { 0 };

		if (copy_from_user(&param, argp, sizeof(param))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			return -EFAULT;
		}
		ret = vl53lb_set_param(drvdata, &param);
		break;
	}
	case IOCTL_XTALK_CALI: {
		struct vl53lb_xtalk_cali *param;

		param = kzalloc(sizeof(*param), GFP_KERNEL);
		if (!param)
			return -ENOMEM;

		if (copy_from_user(param, argp, sizeof(*param))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			ret = -EFAULT;
			goto out_xtalk_cali;
		}
		if (param->in_distance_mode > VL53LB_DISTANCE_MODE__LONG) {
			vl53lb_err(drvdata, "%s: invalid distance mode %u\n", __func__,
				   param->in_distance_mode);
			ret = -EINVAL;
			goto out_xtalk_cali;
		}
		ret = pm_runtime_resume_and_get(&drvdata->client->dev);
		if (ret < 0) {
			vl53lb_err(drvdata, "%s: pm resume failed: %d\n", __func__, (int)ret);
			goto out_xtalk_cali;
		}

		mutex_lock(&drvdata->lock);
		if (drvdata->sensor_state == RANGING_STATE) {
			vl53lb_err(drvdata, "%s: please stop ranging first\n", __func__);
			ret = -EFAULT;
		} else
			ret = vl53lb_cali_xtalk(drvdata, param);
		mutex_unlock(&drvdata->lock);

		pm_runtime_mark_last_busy(&drvdata->client->dev);
		pm_runtime_put_autosuspend(&drvdata->client->dev);
		if (!ret && copy_to_user(argp, param, sizeof(*param))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			ret = -EFAULT;
		}

out_xtalk_cali:
		kfree(param);
		break;
	}
	case IOCTL_SET_XTALK: {
		struct vl53lb_xtalk_data xtalk_data = { 0 };

		if (copy_from_user(&xtalk_data, argp, sizeof(struct vl53lb_xtalk_data))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			return -EFAULT;
		}
		mutex_lock(&drvdata->lock);
		ret = vl53lb_set_xtalk(drvdata, &xtalk_data);
		mutex_unlock(&drvdata->lock);
		break;
	}
	case IOCTL_SET_DELAY: {
		u32 delay_ms;

		if (copy_from_user(&delay_ms, argp, sizeof(delay_ms))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			return -EFAULT;
		}
		ret = vl53lb_set_delay(drvdata, delay_ms);
		break;
	}
	case IOCTL_GET_ENABLED: {
		u32 enabled;

		enabled = vl53lb_get_enabled(drvdata);
		if (copy_to_user(argp, &enabled, sizeof(enabled))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return -EFAULT;
		}
		break;
	}
	case IOCTL_GET_UID: {
		if (copy_to_user(argp, &drvdata->sensor_uid, sizeof(drvdata->sensor_uid))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return -EFAULT;
		}
		break;
	}
	case IOCTL_FLUSH:
		vl53lb_flush(drvdata);
		break;
	case IOCTL_SET_SUSPEND_POWER: {
		u32 suspend_power;

		if (copy_from_user(&suspend_power, argp, sizeof(suspend_power))) {
			vl53lb_err(drvdata, "%s: copy_from_user failed\n", __func__);
			return -EFAULT;
		}
		if (suspend_power >= INVALID_PWR_MODE ||
		    (suspend_power == ULP_MODE && !drvdata->gpio_xshut) ||
		    (suspend_power == RETENTION_MODE && !drvdata->gpio_sync)) {
			vl53lb_err(drvdata, "%s: fail to set the power mode = %u\n", __func__,
				   suspend_power);
			return -EINVAL;
		}
		ret = pm_runtime_resume_and_get(&drvdata->client->dev);
		if (ret < 0) {
			vl53lb_err(drvdata, "%s: pm resume failed: %d\n", __func__, (int)ret);
			return ret;
		}

		mutex_lock(&drvdata->lock);
		drvdata->suspend_power = suspend_power;
		mutex_unlock(&drvdata->lock);

		pm_runtime_mark_last_busy(&drvdata->client->dev);
		pm_runtime_put_autosuspend(&drvdata->client->dev);
		break;
	}
	case IOCTL_GET_NVM_CAL: {
		if (copy_to_user(argp, &drvdata->dev.nvm_cal, sizeof(drvdata->dev.nvm_cal))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return -EFAULT;
		}
		break;
	}
	case IOCTL_GET_CONFIG: {
		uint8_t config_data[VL53LB_EXPECTED_CONFIG_BUFFER_SIZE];

		mutex_lock(&drvdata->lock);
		memcpy(config_data, drvdata->dev.config_data, VL53LB_EXPECTED_CONFIG_BUFFER_SIZE);
		mutex_unlock(&drvdata->lock);
		if (copy_to_user(argp, config_data, sizeof(config_data))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return -EFAULT;
		}
		break;
	}
	case IOCTL_GET_ADAPTIVE_BUF: {
		uint8_t adaptive_buf[VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE];
		int32_t distance_mode;

		mutex_lock(&drvdata->lock);
		if (drvdata->sensor_state != RANGING_STATE ||
		    drvdata->dev.range_config.distance_mode > VL53LB_DISTANCE_MODE__LONG) {
			vl53lb_err(drvdata, "%s: invalid sensor state(%u) or distance mode(%u)\n",
				   __func__, drvdata->sensor_state,
				   drvdata->dev.range_config.distance_mode);
			mutex_unlock(&drvdata->lock);
			return -EINVAL;
		}
		distance_mode = drvdata->dev.range_config.distance_mode;
		memcpy(adaptive_buf, drvdata->dev.adaptive_buf[distance_mode],
		       VL53LB_DEF__HIP2_ADAPTIVE_BUFFER_SIZE);
		mutex_unlock(&drvdata->lock);
		if (copy_to_user(argp, adaptive_buf, sizeof(adaptive_buf))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return -EFAULT;
		}
		break;
	}
	case IOCTL_GET_TEST_VERSION: {
		if (copy_to_user(argp, &drvdata->test_version, sizeof(drvdata->test_version))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return -EFAULT;
		}
		break;
	}
	default:
		return -EINVAL;
	}
	return ret;
}

#ifdef CONFIG_COMPAT
/**
 * vl53lb_compat_ioctl() - 32-bit compatibility IOCTL handler.
 * @file: File handle from user space.
 * @cmd:  IOCTL command.
 * @arg:  32-bit user-space argument pointer.
 *
 * Thin wrapper that forwards to vl53lb_ioctl() with a compat pointer.
 */
static long vl53lb_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return vl53lb_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

/**
 * vl53lb_read_raw_data() - Read raw debug samples from the driver.
 * @file: File handle from user space.
 * @buf:  User-space buffer to copy data into.
 * @count: Size of the user buffer in bytes.
 * @ppos: File position pointer (ignored).
 */
static ssize_t vl53lb_read_raw_data(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct vl53lb_drvdata *drvdata;
	struct vl53lb_debug_sample sample = { 0 };
	size_t size = 0;

	(void)ppos;

	if (!file || !file->private_data)
		return -ENODEV;

	drvdata = container_of(file->private_data, struct vl53lb_drvdata, misc);

	while ((size + sizeof(sample)) <= count) {
		mutex_lock(&drvdata->lock);
		if (!drvdata->dev.psample_ring) {
			mutex_unlock(&drvdata->lock);
			return size ? size : -EINVAL;
		}
		if (drvdata->dev.psample_ring->read_pos == drvdata->dev.psample_ring->write_pos) {
			mutex_unlock(&drvdata->lock);
			break;
		}
		sample = drvdata->dev.psample_ring->sample[drvdata->dev.psample_ring->read_pos];
		drvdata->dev.psample_ring->read_pos =
			(drvdata->dev.psample_ring->read_pos + 1) % VL53LB_SAMPLE_NUM;
		mutex_unlock(&drvdata->lock);

		if (copy_to_user(buf + size, &sample, sizeof(sample))) {
			vl53lb_err(drvdata, "%s: copy_to_user failed\n", __func__);
			return size ? size : -EFAULT;
		}
		size += sizeof(sample);
	}
	return size;
}

static const struct file_operations vl53lb_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = vl53lb_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = vl53lb_compat_ioctl,
#endif
	.read = vl53lb_read_raw_data,
	.llseek = noop_llseek,
};

/**
 * vl53lb_on_newdata_event() - Report latest measurement via input device.
 * @drvdata: Driver private data.
 *
 * Packs the current range_data fields into the configured EV_ABS axes
 * (see ABS_* mappings) and reports them via input_report_abs(), followed
 * by input_sync().
 */
static void vl53lb_on_newdata_event(struct vl53lb_drvdata *drvdata)
{
	struct input_dev *input = drvdata->input;
	struct vl53lb_range_data *pdata = &drvdata->range_data;
	u32 time_stamp_sec, time_stamp_usec, tmp_data;

	if (pdata->num_obj == 0)
		return;

	time_stamp_sec = (pdata->time_stamp_us / 1000000) & 0x7FFFFFFF;
	time_stamp_usec = pdata->time_stamp_us % 1000000;
	input_report_abs(input, ABS_TIMESTAMP_SEC, time_stamp_sec);
	input_report_abs(input, ABS_TIMESTAMP_USEC, time_stamp_usec);
	tmp_data = pdata->target[0].distance_mm << 16 | pdata->target[0].range_sigma_mm;
	input_report_abs(input, ABS_OBJ0_DIST_SIGMA, tmp_data);
	tmp_data = pdata->target[0].range_mm_min << 16 | pdata->target[0].range_mm_max;
	input_report_abs(input, ABS_OBJ0_NEAR_FAR, tmp_data);
	input_report_abs(input, ABS_OBJ0_SIGNAL_RATE, pdata->target[0].signal_rate_mcps_per_spad);
	input_report_abs(input, ABS_AMBIENT_RATE, pdata->ambient_rate_mcps_per_spad);
	tmp_data = (pdata->xtalk_change << 16) | (pdata->stream_count << 8) |
		   ((pdata->num_obj & 0x3) << 6) | (0x1 << 2);
	input_report_abs(input, ABS_XC_SC_OBJ_NUM_ROI, tmp_data);
	tmp_data = (pdata->dmax << 16) | pdata->rtn_rate_fractional_bits;
	input_report_abs(input, ABS_DMAX_FRAC_BITS, tmp_data);
	input_report_abs(input, ABS_XTALK_VALUE, pdata->xtalk_value);

	if (pdata->num_obj > 1) {
		tmp_data = pdata->target[1].distance_mm << 16 | pdata->target[1].range_sigma_mm;
		input_report_abs(input, ABS_OBJ1_DIST_SIGMA, tmp_data);
		tmp_data = pdata->target[1].range_mm_min << 16 | pdata->target[1].range_mm_max;
		input_report_abs(input, ABS_OBJ1_NEAR_FAR, tmp_data);
		input_report_abs(input, ABS_OBJ1_SIGNAL_RATE,
				 pdata->target[1].signal_rate_mcps_per_spad);
		tmp_data = pdata->spad_count << 16 | (pdata->target[1].range_status << 8) |
			   pdata->target[0].range_status;
	} else {
		input_report_abs(input, ABS_OBJ1_DIST_SIGMA, 0xFFFFFFFF);
		input_report_abs(input, ABS_OBJ1_NEAR_FAR, 0xFFFFFFFF);
		input_report_abs(input, ABS_OBJ1_SIGNAL_RATE, 0xFFFFFFFF);
		tmp_data = pdata->spad_count << 16 | (0xFF << 8) | pdata->target[0].range_status;
	}
	input_report_abs(input, ABS_SPAD_COUNT_STATUS, tmp_data);
	input_sync(input);
}

/**
 * vl53lb_data_process() - Fetch and process new data from the sensor.
 * @drvdata: Driver private data.
 *
 * Checks data-ready status, reads and processes range results, updates
 * cached range_data, signals completion to blocking readers, and reports
 * events via input subsystem.
 *
 * Returns: 0 on success, negative error code on failure.
 */
static int vl53lb_data_process(struct vl53lb_drvdata *drvdata)
{
	VL53LB_Error status;
	uint8_t is_ready;
	struct vl53lb_range_data *pdata = &drvdata->range_data;
	struct vl53lb_results_targets_data *ptargets = &drvdata->dev.results.targets;
	struct timespec64 ts;
	int i;
	uint8_t error = 0;

	status = VL53LB_CheckForDataReady(&drvdata->dev, &is_ready);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_CheckForDataReady", status);
		return (int)status;
	}
	if (!is_ready) {
		vl53lb_dbg(drvdata, "%s: data not ready yet\n", __func__);
		return 0;
	}
	status = VL53LB_CheckError(&drvdata->dev, &error);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_CheckError", status);
		return (int)status;
	}
	if (error) {
		if (error == VL53LB_ERROR_RESTART_RANGE) {
			status = vl53lb_stop(drvdata);
			if (status)
				vl53lb_warn(drvdata, "%s: vl53lb_stop failed. %d\n", __func__,
					    status);
			status = vl53lb_reset(drvdata);
			if (status != 0)
				return status;
			vl53lb_start(drvdata);
		} else
			vl53lb_warn(drvdata, "%s: mcu shows error=%d. drop data\n", __func__,
				    error);
		return 0;
	}

	ktime_get_real_ts64(&ts);
	status = VL53LB_GetResult(&drvdata->dev);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_GetResult", status);
		return (int)status;
	}
	pdata->time_stamp_us = (u64)ts.tv_sec * USEC_PER_SEC + (ts.tv_nsec / NSEC_PER_USEC);
	pdata->stream_count = drvdata->dev.results.meta.stream_count;
	pdata->ambient_rate_mcps_per_spad = drvdata->dev.results.channel.amb_rate_mcps_per_spad;
	pdata->rtn_rate_fractional_bits = drvdata->dev.results.common.rate_fractional_bits;
	pdata->spad_count = drvdata->dev.results.channel.effective_spad_count;
	pdata->dmax = drvdata->dev.results.channel.system_dmax;
	pdata->xtalk_change = drvdata->dev.results.xtalk.xtalk_monitor_changed_flag;
	pdata->xtalk_value =
		(u32)((drvdata->dev.results.xtalk.xtalk_applied_mcps_per_spad * 1000000ULL) >>
		      drvdata->dev.results.xtalk.xtalk_rate_fractional_bits);
	pdata->xtalk_monitor =
		(u32)((drvdata->dev.results.xtalk.xtalk_monitor_mcps_per_spad * 1000000ULL) >>
		      drvdata->dev.results.xtalk.xtalk_rate_fractional_bits);
	pdata->num_obj = (u8)min_t(u32, ptargets->no_of_targets, VL53LB_TARGETS_PER_ZONE);

	for (i = 0; i < pdata->num_obj; i++) {
		pdata->target[i].range_status = ptargets->targets[i].target_status;
		pdata->target[i].distance_mm = ptargets->targets[i].median_range_mm;
		pdata->target[i].range_mm_min = ptargets->targets[i].median_range_mm_min;
		pdata->target[i].range_mm_max = ptargets->targets[i].median_range_mm_max;
		pdata->target[i].range_sigma_mm = ptargets->targets[i].median_sigma_mm;
		pdata->target[i].signal_rate_mcps_per_spad =
			ptargets->targets[i].peak_rate_mcps_per_spad;
		pdata->target[i].range_snr = ptargets->targets[i].median_range_snr;
		pdata->target[i].reflectance_pc = (u16)ptargets->targets[i].target_reflectance_pc;
	}

	complete(&drvdata->completion);
	vl53lb_on_newdata_event(drvdata);
#ifdef MOT_DRV_TOF
	vl53lb_info(drvdata, "%s: [%llu, %4u, %6u, %4u, %4u, %6u, %4u, %6u, %6u, %u]\n", __func__,
		   pdata->time_stamp_us, pdata->stream_count, pdata->ambient_rate_mcps_per_spad,
		   pdata->rtn_rate_fractional_bits, pdata->spad_count, pdata->dmax,
		   pdata->xtalk_change, pdata->xtalk_value, pdata->xtalk_monitor,
		   (unsigned int)drvdata->dev.print_raw_data_count);
	drvdata->dev.print_raw_data_count++;
#else
	vl53lb_dbg(drvdata, "%s: [%llu, %4u, %6u, %4u, %4u, %6u, %4u, %6u, %6u]\n", __func__,
		   pdata->time_stamp_us, pdata->stream_count, pdata->ambient_rate_mcps_per_spad,
		   pdata->rtn_rate_fractional_bits, pdata->spad_count, pdata->dmax,
		   pdata->xtalk_change, pdata->xtalk_value, pdata->xtalk_monitor);
#endif //MOT_DRV_TOF
	for (i = 0; i < pdata->num_obj; i++) {
		vl53lb_info(drvdata, "%s: [%4u, %4u, %4u, %4u, %4u, %4u, %6u, %6u, %6u]\n", __func__,
			   pdata->num_obj, pdata->target[i].range_status,
			   pdata->target[i].distance_mm, pdata->target[i].range_mm_min,
			   pdata->target[i].range_mm_max, pdata->target[i].range_sigma_mm,
			   pdata->target[i].signal_rate_mcps_per_spad, pdata->target[i].range_snr,
			   pdata->target[i].reflectance_pc);
	}
	vl53lb_insert_flush_events(drvdata);
	return 0;
}

/**
 * vl53lb_work_handler() - Delayed work handler for polling/IRQ processing.
 * @work: Work structure embedded in drvdata->dwork.
 *
 * Called either from polling timer or scheduled by the IRQ handler.
 * Processes new data if ranging is active and re-schedules itself in
 * polling mode.
 */
static void vl53lb_work_handler(struct work_struct *work)
{
	struct vl53lb_drvdata *drvdata = container_of(work, struct vl53lb_drvdata, dwork.work);
	u32 polling_time = 0;

	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return;
	}
	if (drvdata->sensor_state == RANGING_STATE) {
		vl53lb_data_process(drvdata);
		polling_time = drvdata->polling_time;
	}
	mutex_unlock(&drvdata->lock);
	if (polling_time)
		schedule_delayed_work(&drvdata->dwork, msecs_to_jiffies(polling_time));
}

/**
 * vl53lb_intr_handler() - IRQ handler for sensor interrupt.
 * @irq:    IRQ number.
 * @dev_id: Pointer to drvdata.
 *
 * In interrupt mode (polling_time == 0), schedules the work handler
 * to process new data.
 *
 * Returns: IRQ_HANDLED.
 */
static irqreturn_t vl53lb_intr_handler(int irq, void *dev_id)
{
	(void)irq;
	struct vl53lb_drvdata *drvdata = (struct vl53lb_drvdata *)dev_id;

	if (READ_ONCE(drvdata->sensor_state) == RANGING_STATE && !READ_ONCE(drvdata->polling_time))
		schedule_delayed_work(&drvdata->dwork, 0);
	return IRQ_HANDLED;
}

/**
 * vl53lb_quiesce() - Stop ranging and cancel pending work.
 * @drvdata: Driver private data.
 *
 * Stops ranging if active and cancels pending delayed work. Callers must disable
 * runtime PM first; this function also releases the active ranging PM reference.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static int vl53lb_quiesce(struct vl53lb_drvdata *drvdata)
{
	int ret = 0;
	enum vl53lb_state sensor_state;

	mutex_lock(&drvdata->lock);
	sensor_state = drvdata->sensor_state;
	if (sensor_state == RANGING_STATE)
		ret = vl53lb_stop(drvdata);
	mutex_unlock(&drvdata->lock);
	cancel_delayed_work_sync(&drvdata->dwork);
	if (sensor_state == RANGING_STATE)
		pm_runtime_put_noidle(&drvdata->client->dev);
	if (ret)
		vl53lb_warn(drvdata, "%s: vl53lb_stop failed: %d\n", __func__, ret);
	complete_all(&drvdata->completion);
	return ret;
}

/**
 * vl53lb_parse_dt() - Parse device tree properties and request GPIOs/IRQ.
 * @dev:     Device node.
 * @drvdata: Driver private data to be filled.
 *
 * Parses dev_num, power/xshut/sync GPIOs, and optional irq or polling_time
 * configuration from device tree.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static int vl53lb_parse_dt(struct device *dev, struct vl53lb_drvdata *drvdata)
{
	int ret = 0;
	struct gpio_desc *gpio_int, *gpio_pwr;

	if (of_find_property(dev->of_node, "dev_num", NULL)) {
		of_property_read_s32(dev->of_node, "dev_num", &drvdata->dev_num);
		dev_info(dev, "dev_num = %d\n", drvdata->dev_num);
		snprintf(drvdata->devname, sizeof(drvdata->devname), "vl53lb-%d", drvdata->dev_num);
	} else {
		drvdata->dev_num = -1;
		strscpy(drvdata->devname, "vl53lb", sizeof(drvdata->devname));
	}

#ifdef MOT_DRV_TOF
	usleep_range(3000, 4000);
#endif

	gpio_pwr = devm_gpiod_get_optional(dev, "pwr", GPIOD_OUT_HIGH);
	if (IS_ERR(gpio_pwr))
		dev_info(dev, "failed to get pwr (%ld)\n", PTR_ERR(gpio_pwr));
	else if (!gpio_pwr)
		dev_info(dev, "pwr is not configured\n");

#ifdef MOT_DRV_TOF
	usleep_range(4000, 5000);
#endif

	drvdata->gpio_xshut = devm_gpiod_get_optional(dev, "xshut", GPIOD_OUT_LOW);
	if (IS_ERR(drvdata->gpio_xshut)) {
		dev_info(dev, "failed to get xshut (%ld)\n", PTR_ERR(drvdata->gpio_xshut));
		drvdata->gpio_xshut = NULL;
	} else if (!drvdata->gpio_xshut) {
		dev_info(dev, "xshut is not configured\n");
	}

	drvdata->gpio_sync = devm_gpiod_get_optional(dev, "sync", GPIOD_OUT_HIGH);
	if (IS_ERR(drvdata->gpio_sync)) {
		dev_info(dev, "failed to get sync (%ld)\n", PTR_ERR(drvdata->gpio_sync));
		drvdata->gpio_sync = NULL;
	} else if (!drvdata->gpio_sync) {
		dev_info(dev, "sync is not configured\n");
	}
	drvdata->dev.core_dev.iodata.gpio_sync = drvdata->gpio_sync;

	gpio_int = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (!gpio_int || IS_ERR(gpio_int)) {
		dev_info(dev, "irq error or not configured (%d)\n", PTR_ERR_OR_ZERO(gpio_int));
		drvdata->irq = -1;
		if (of_find_property(dev->of_node, "polling_time", NULL))
			of_property_read_u32(dev->of_node, "polling_time", &drvdata->polling_time);
		if (drvdata->polling_time == 0)
			drvdata->polling_time = 50;
		dev_info(dev, "polling_time = %d\n", drvdata->polling_time);
	} else {
		drvdata->irq = gpiod_to_irq(gpio_int);
		if (drvdata->irq < 0) {
			ret = drvdata->irq;
			dev_err(dev, "failed to get irq: %d\n", ret);
			return ret;
		}
		ret = devm_request_threaded_irq(dev, drvdata->irq, NULL, vl53lb_intr_handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "vl53lb_intr",
						drvdata);
		if (ret)
			dev_err(dev, "failed to request irq thread (%d)\n", ret);
	}
	return ret;
}

/**
 * vl53lb_detect() - Check that a VL53LB device is present and responsive.
 * @drvdata: Driver private data.
 *
 * Performs a hardware reset via XSHUT GPIO and reads the device ID
 * register to validate the sensor.
 *
 * Returns: 0 on success, -ENODEV if the sensor is not detected.
 */
static int vl53lb_detect(struct vl53lb_drvdata *drvdata)
{
	int ret = 0;
	uint32_t sensor_id = 0;

	if (drvdata->gpio_xshut) {
		gpiod_set_value_cansleep(drvdata->gpio_xshut, 1);
#ifdef MOT_DRV_TOF
		usleep_range(3000, 4000);
#else
		usleep_range(500, 600);
#endif
	}
	ret = vl53lb_read32(&drvdata->dev.core_dev, GO2HOST_STATUS__DEVICE_ID, &sensor_id);
	if (ret || sensor_id != VL53LB_DEVICE_ID) {
		vl53lb_err(drvdata, "%s: failed to read sensor id 0x%x, ret=%d\n", __func__,
			   sensor_id, ret);
		ret = -ENODEV;
	} else {
		vl53lb_info(drvdata, "%s: sensor id : 0x%x\n", __func__, sensor_id);
	}
	return ret;
}

/**
 * vl53lb_register_device() - Register misc and input devices for user-space.
 * @drvdata: Driver private data.
 *
 * Creates a misc device (/dev/vl53lb*) for IOCTL access and an input
 * device to report range events.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static int vl53lb_register_device(struct vl53lb_drvdata *drvdata)
{
	int ret = 0;

	/* register input device */
	drvdata->input = devm_input_allocate_device(&drvdata->client->dev);
	if (!drvdata->input) {
		vl53lb_err(drvdata, "%s: Failed to allocate input device\n", __func__);
		return -ENOMEM;
	}
	if (drvdata->dev_num >= 0)
		drvdata->input->name = devm_kasprintf(&drvdata->client->dev, GFP_KERNEL,
						      "%s dTOF sensor", drvdata->devname);
	else
		drvdata->input->name = "VL53LB dTOF sensor";
	set_bit(EV_ABS, drvdata->input->evbit);
	input_set_abs_params(drvdata->input, ABS_TIMESTAMP_SEC, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_TIMESTAMP_USEC, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_OBJ0_DIST_SIGMA, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_OBJ0_NEAR_FAR, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_OBJ1_DIST_SIGMA, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_OBJ1_NEAR_FAR, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_OBJ0_SIGNAL_RATE, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_OBJ1_SIGNAL_RATE, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_DMAX_FRAC_BITS, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_AMBIENT_RATE, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_FLUSH, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_SPAD_COUNT_STATUS, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_XC_SC_OBJ_NUM_ROI, 0, 0x7fffffff, 0, 0);
	input_set_abs_params(drvdata->input, ABS_XTALK_VALUE, 0, 0x7fffffff, 0, 0);

	drvdata->input->dev.parent = &drvdata->client->dev;
	drvdata->input->dev.groups = vl53lb_attr_groups;
	input_set_drvdata(drvdata->input, drvdata);
	ret = input_register_device(drvdata->input);
	if (ret) {
		vl53lb_err(drvdata, "%s: Failed to register input device\n", __func__);
		return ret;
	}

	/* register misc device */
	drvdata->misc.minor = MISC_DYNAMIC_MINOR;
	drvdata->misc.fops = &vl53lb_fops;
	drvdata->misc.name = drvdata->devname;
	ret = misc_register(&drvdata->misc);
	if (ret) {
		vl53lb_err(drvdata, "%s: Error for misc_register %d\n", __func__, ret);
		return ret;
	}

	return 0;
}

/**
 * vl53lb_i2c_probe() - I2C probe callback for VL53LB driver.
 * @client: I2C client.
 * @id:     I2C device ID (only for older kernels).
 *
 * Allocates and initializes driver data, parses DT, detects the sensor,
 * loads NVM calibration, sets default configuration and registers
 * misc/input devices.
 *
 * Returns: 0 on success, negative errno on failure.
 */
#if KERNEL_VERSION(6, 3, 0) > LINUX_VERSION_CODE
static int vl53lb_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
#else
static int vl53lb_i2c_probe(struct i2c_client *client)
#endif
{
#if KERNEL_VERSION(6, 3, 0) > LINUX_VERSION_CODE
	(void)id;
#endif
	int ret;
	VL53LB_Error status;
	struct vl53lb_drvdata *drvdata;

	drvdata = devm_kzalloc(&client->dev, sizeof(*drvdata), GFP_KERNEL);
	if (!drvdata)
		return -ENOMEM;
	drvdata->client = client;
	drvdata->dev.core_dev.iodata.client = client;
	dev_info(&client->dev, "%s: driver v%s, i2c name=%s, addr=0x%x\n", __func__,
		 VL53LB_DRIVER_VERSION, client->adapter->name, client->addr);

	mutex_init(&drvdata->lock);
	init_completion(&drvdata->completion);
	INIT_DELAYED_WORK(&drvdata->dwork, vl53lb_work_handler);

	ret = vl53lb_parse_dt(&client->dev, drvdata);
	if (ret) {
		dev_err(&client->dev, "parse dts failed: %d\n", ret);
		return ret;
	}
	ret = vl53lb_detect(drvdata);
	if (ret) {
		dev_err(&client->dev, "sensor detect failed: %d\n", ret);
		return ret;
	}
	status = VL53LB_GetUID(&drvdata->dev, &drvdata->sensor_uid);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_GetUID", status);
		return -EIO;
	}
	status = VL53LB_GetTestVersion(&drvdata->dev, &drvdata->test_version);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_GetTestVersion", status);
		return -EIO;
	}
	status = VL53LB_ReadNVMCali(&drvdata->dev);
	if (status) {
		vl53lb_log_api_error(drvdata, __func__, "VL53LB_ReadNVMCali", status);
		return -EIO;
	}
	drvdata->range_mode = VL53LB_RANGING_MODE_CONTINUOUS;
	drvdata->distance_mode = VL53LB_DISTANCE_MODE__LONG;
	drvdata->range_timing.range_rate_hz = 30;
	drvdata->range_timing.integration_time_us = 28300;
	drvdata->sensor_state = PROBE_STATE;
	if (drvdata->gpio_sync)
		drvdata->suspend_power = RETENTION_MODE;
	else if (drvdata->gpio_xshut)
		drvdata->suspend_power = ULP_MODE;
	else
		drvdata->suspend_power = SW_STDBY_MODE;

	i2c_set_clientdata(client, drvdata);

	pm_runtime_set_active(&client->dev);
	pm_runtime_set_autosuspend_delay(&client->dev, VL53LB_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(&client->dev);
	pm_runtime_enable(&client->dev);
	pm_runtime_get_noresume(&client->dev);

	ret = vl53lb_register_device(drvdata);
	if (ret) {
		dev_err(&client->dev, "register device failed: %d\n", ret);
		pm_runtime_put_noidle(&client->dev);
		pm_runtime_disable(&client->dev);
		return ret;
	}

	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return ret;
}

/**
 * vl53lb_i2c_remove() - I2C remove callback for VL53LB driver.
 * @client: I2C client.
 *
 * Stops ranging, cancels any pending work, deregisters misc and input
 * devices and removes sysfs group.
 *
 * Returns: 0 on success (on kernels that expect a return value).
 */
#if KERNEL_VERSION(6, 1, 0) > LINUX_VERSION_CODE
static int vl53lb_i2c_remove(struct i2c_client *client)
#else
static void vl53lb_i2c_remove(struct i2c_client *client)
#endif
{
	struct vl53lb_drvdata *drvdata;

	drvdata = i2c_get_clientdata(client);
	if (!drvdata) {
		dev_err(&client->dev, "%s: can't remove %p\n", __func__, client);
	} else {
		mutex_lock(&drvdata->lock);
		drvdata->shutting_down = true;
		mutex_unlock(&drvdata->lock);
		pm_runtime_get_noresume(&client->dev);
		pm_runtime_disable(&client->dev);
		vl53lb_quiesce(drvdata);
		pm_runtime_put_noidle(&client->dev);
		misc_deregister(&drvdata->misc);
		if (drvdata->gpio_xshut)
			gpiod_set_value_cansleep(drvdata->gpio_xshut, 0);
		mutex_lock(&drvdata->lock);
		kfree(drvdata->dev.psample_ring);
		drvdata->dev.psample_ring = NULL;
		mutex_unlock(&drvdata->lock);
	}

#if KERNEL_VERSION(6, 1, 0) > LINUX_VERSION_CODE
	return 0;
#endif
}

/**
 * vl53lb_runtime_resume() - Resume device from runtime suspend.
 * @dev: Device pointer associated with the I2C client.
 *
 * Restores device accessibility depending on the configured suspend power
 * mode. In ULP mode it powers the device back through XSHUT and may
 * reinitialize the sensor. In retention mode it exits retention and
 * reapplies the cached range configuration when needed.
 *
 * Returns: 0 on success, negative errno or VL53LB error code on failure.
 */
static int vl53lb_runtime_resume(struct device *dev)
{
	int ret = 0;
	VL53LB_Error status = VL53LB_ERR_NONE;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	dev_info(dev, "vl53lb runtime resume\n");
	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return -ESHUTDOWN;
	}
	switch (drvdata->suspend_power) {
	case ULP_MODE:
		gpiod_set_value_cansleep(drvdata->gpio_xshut, 1);
#ifdef MOT_DRV_TOF
		usleep_range(3000, 4000);
#else
		usleep_range(500, 600);
#endif
		if (drvdata->sensor_state != PROBE_STATE)
			drvdata->resume_reinit = true;
		dev_info(dev, "%s: ==> exit ulp mode\n", __func__);
		break;
	case RETENTION_MODE:
		status = VL53LB_ExitRetention(&drvdata->dev);
		if (status) {
			vl53lb_log_api_error(drvdata, __func__, "VL53LB_ExitRetention", status);
			ret = -EIO;
			break;
		}
		dev_info(dev, "%s: ==> exit retention mode, ranging mode=%d\n", __func__,
			 drvdata->dev.range_config.range_mode);
		break;
	default:
		break;
	}
	mutex_unlock(&drvdata->lock);
	return ret;
}

/**
 * vl53lb_runtime_suspend() - Put device into the configured runtime suspend mode.
 * @dev: Device pointer associated with the I2C client.
 *
 * Enters ULP mode or retention mode when the sensor is not actively ranging.
 * Suspend is rejected with -EBUSY if a ranging session is still in progress.
 *
 * Returns: 0 on success, negative errno on failure.
 */
static int vl53lb_runtime_suspend(struct device *dev)
{
	int ret = 0;
	VL53LB_Error status = VL53LB_ERR_NONE;
	struct vl53lb_drvdata *drvdata = dev_get_drvdata(dev);

	if (!drvdata) {
		dev_err(dev, "%s: drvdata is NULL\n", __func__);
		return -ENODEV;
	}

	dev_info(dev, "vl53lb runtime suspend\n");
	mutex_lock(&drvdata->lock);
	if (drvdata->shutting_down) {
		mutex_unlock(&drvdata->lock);
		return -ESHUTDOWN;
	}
	switch (drvdata->suspend_power) {
	case ULP_MODE:
		if (drvdata->sensor_state != RANGING_STATE) {
			gpiod_set_value_cansleep(drvdata->gpio_xshut, 0);
#ifdef MOT_DRV_TOF
			usleep_range(3000, 4000);
#endif
			dev_info(dev, "==> enter ulp mode\n");
		} else {
			dev_err(dev, "%s: can't enter ulp during ranging\n", __func__);
			ret = -EBUSY;
		}
		break;
	case RETENTION_MODE:
		if (drvdata->sensor_state != RANGING_STATE) {
			if (drvdata->sensor_state == PROBE_STATE || drvdata->resume_reinit) {
				status = VL53LB_SensorInit(&drvdata->dev);
				if (status) {
					vl53lb_log_api_error(drvdata, __func__, "VL53LB_SensorInit",
							     status);
					mutex_unlock(&drvdata->lock);
					return -EIO;
				}
				drvdata->resume_reinit = false;
			}
			status = VL53LB_EnterRetention(&drvdata->dev);
			if (status) {
				vl53lb_log_api_error(drvdata, __func__, "VL53LB_EnterRetention",
						     status);
				ret = -EIO;
			} else
				dev_info(dev, "%s: ==> enter retention mode, ranging mode=%d\n",
					 __func__, drvdata->dev.range_config.range_mode);
		} else {
			dev_err(dev, "%s: can't enter retention during ranging\n", __func__);
			ret = -EBUSY;
		}
		break;
	default:
		break;
	}
	mutex_unlock(&drvdata->lock);
	return ret;
}

static const struct dev_pm_ops vl53lb_pm_ops = { SET_RUNTIME_PM_OPS(vl53lb_runtime_suspend,
								    vl53lb_runtime_resume, NULL) };

/**
 * vl53lb_shutdown() - I2C shutdown callback for VL53LB driver.
 * @client: I2C client.
 *
 * Stops ranging, cancels any pending work, and powers down the sensor via XSHUT GPIO.
 * This function is called during driver removal or system shutdown to ensure the sensor
 * is in a safe state.
 */
static void vl53lb_shutdown(struct i2c_client *client)
{
	struct vl53lb_drvdata *drvdata = i2c_get_clientdata(client);

	if (!drvdata) {
		dev_err(&client->dev, "%s: drvdata is NULL\n", __func__);
		return;
	}

	mutex_lock(&drvdata->lock);
	drvdata->shutting_down = true;
	mutex_unlock(&drvdata->lock);
	pm_runtime_get_noresume(&client->dev);
	pm_runtime_disable(&client->dev);
	vl53lb_quiesce(drvdata);
	pm_runtime_put_noidle(&client->dev);
	if (drvdata->gpio_xshut)
		gpiod_set_value_cansleep(drvdata->gpio_xshut, 0);
}

static const struct of_device_id vl53lb_dt_ids[] = {
	{ .compatible = "st,vl53lb" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, vl53lb_dt_ids);

static const struct i2c_device_id vl53lb_i2c_id[] = {
	{ "vl53lb", 0 },
	{},
};
MODULE_DEVICE_TABLE(i2c, vl53lb_i2c_id);

/* I2C driver descriptor for the VL53LB sensor. */
static struct i2c_driver vl53lb_i2c_driver = {
	.driver = {
			.name = "vl53lb",
			.owner = THIS_MODULE,
			.of_match_table = vl53lb_dt_ids,
			.pm = &vl53lb_pm_ops,
		},
	.probe = vl53lb_i2c_probe,
	.remove = vl53lb_i2c_remove,
	.shutdown = vl53lb_shutdown,
	.id_table = vl53lb_i2c_id,
};

module_i2c_driver(vl53lb_i2c_driver);

MODULE_VERSION(VL53LB_DRIVER_VERSION);
MODULE_AUTHOR("Pengfei Mao <peng-fei.mao@st.com>");
MODULE_DESCRIPTION("VL53LB dTOF driver");
MODULE_LICENSE("Dual BSD/GPL");
