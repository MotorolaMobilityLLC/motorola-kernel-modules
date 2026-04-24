// SPDX-License-Identifier: GPL-2.0-only OR BSD-3-Clause
/**
 ******************************************************************************
 * @file    platform.c
 * @brief   Linux kernel platform layer for VL53LB I2C access and timing.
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

#include "platform.h"
#include "vl53lb_module.h"
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>

#define MS_TO_US(ms) ((ms)*1000U)
#define MAX_COUNT 1000

#define VL53LB_I2C_CHUNK_SIZE 256U

uint8_t vl53lb_write(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t *p_value,
		     uint32_t size)
{
	int ret = 0;
	struct VL53LB_Dev *dev = container_of(p_dev, struct VL53LB_Dev, core_dev);
	struct vl53lb_drvdata *drvdata = container_of(dev, struct vl53lb_drvdata, dev);
	struct i2c_client *client = drvdata->client;
	struct i2c_msg msg;
	uint16_t reg_addr;
	uint32_t remaining;
	uint16_t len;
	uint32_t offset = 0;
	u8 buf[2 + VL53LB_I2C_CHUNK_SIZE];

	if (!p_value && size > 0)
		return VL53LB_ERROR_INVALID_ARGUMENT;

	//Moto CR IKSWA17-1819: add debug log for IIC
	//max 64 size to avoid poor system performance
	//dev_info(&client->dev, "wangdp11%s: addr=0x%04x size=%u val=%*ph\n",
	//	 __func__, RegisterAdress, size, (int)(size > 64 ? 64 : size), p_value);
	//dev_info(&client->dev, "%s: addr=0x%04x size=%u\n",
	//	 __func__, RegisterAdress, size);
	//print_hex_dump(KERN_INFO, "val: ", DUMP_PREFIX_NONE, 16, 1, p_value, size, false);

	while (offset < size) {
		remaining = size - offset;
		len = (remaining > VL53LB_I2C_CHUNK_SIZE) ? VL53LB_I2C_CHUNK_SIZE : remaining;
		reg_addr = RegisterAdress + offset;

		buf[0] = (reg_addr >> 8) & 0xFF;
		buf[1] = reg_addr & 0xFF;

		if (len > 0)
			memcpy(buf + 2, p_value + offset, len);

		msg.addr = client->addr;
		msg.flags = 0;
		msg.buf = buf;
		msg.len = len + 2;

		ret = i2c_transfer(client->adapter, &msg, 1);
		if (ret != 1) {
			dev_err(&client->dev, "%s: i2c_transfer error [%d], offset=%u\n", __func__,
				ret, offset);
			return VL53LB_ERROR_CONTROL_INTERFACE;
		}

		offset += len;
	}

	return VL53LB_ERROR_NONE;
}

uint8_t vl53lb_read(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t *p_value,
		    uint32_t size)
{
	int ret = 0;
	struct VL53LB_Dev *dev = container_of(p_dev, struct VL53LB_Dev, core_dev);
	struct vl53lb_drvdata *drvdata = container_of(dev, struct vl53lb_drvdata, dev);
	struct i2c_client *client = drvdata->client;
	uint32_t offset = 0;
	struct i2c_msg msg[2];
	uint16_t reg_addr;
	uint32_t remaining;
	uint16_t len;
	u8 buf[2];

	if (size == 0 || !p_value)
		return VL53LB_ERROR_INVALID_ARGUMENT;

	while (offset < size) {
		remaining = size - offset;
		len = (remaining > VL53LB_I2C_CHUNK_SIZE) ? VL53LB_I2C_CHUNK_SIZE : remaining;
		reg_addr = RegisterAdress + offset;

		buf[0] = (reg_addr >> 8) & 0xFF;
		buf[1] = reg_addr & 0xFF;

		msg[0].addr = client->addr;
		msg[0].flags = 0;
		msg[0].buf = buf;
		msg[0].len = 2;

		msg[1].addr = client->addr;
		msg[1].flags = I2C_M_RD;
		msg[1].buf = p_value + offset;
		msg[1].len = len;

		ret = i2c_transfer(client->adapter, msg, 2);
		if (ret != 2) {
			dev_err(&client->dev, "%s: i2c_transfer error [%d], offset=%u\n", __func__,
				ret, offset);
			return VL53LB_ERROR_CONTROL_INTERFACE;
		}

		offset += len;
	}
	//Moto CR IKSWA17-1819: add debug log for IIC
	//max 64 size to avoid poor system performance
	//dev_info(&client->dev, "%s: addr=0x%04x size=%u val=%*ph\n",
	//	 __func__, RegisterAdress, size, (int)(size > 64 ? 64 : size), p_value);
	//dev_info(&client->dev, "%s: addr=0x%04x size=%u\n",
	//	 __func__, RegisterAdress, size);
	//print_hex_dump(KERN_INFO, "val: ", DUMP_PREFIX_NONE, 16, 1, p_value, size, false);

	return VL53LB_ERROR_NONE;
}

uint8_t vl53lb_read32(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint32_t *p_value)
{
	return vl53lb_read(p_dev, RegisterAdress, (uint8_t *)p_value, 4);
}

uint8_t vl53lb_read16(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint16_t *p_value)
{
	return vl53lb_read(p_dev, RegisterAdress, (uint8_t *)p_value, 2);
}

uint8_t vl53lb_read8(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t *p_value)
{
	return vl53lb_read(p_dev, RegisterAdress, p_value, 1);
}

uint8_t vl53lb_write8(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint8_t value)
{
	return vl53lb_write(p_dev, RegisterAdress, &value, 1);
}

uint8_t vl53lb_write16(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint16_t value)
{
	return vl53lb_write(p_dev, RegisterAdress, (uint8_t *)&value, 2);
}

uint8_t vl53lb_write32(vl53lb_configuration_t *p_dev, uint16_t RegisterAdress, uint32_t value)
{
	return vl53lb_write(p_dev, RegisterAdress, (uint8_t *)&value, 4);
}

uint8_t vl53lb_wait_ms(vl53lb_configuration_t *p_dev, uint32_t delay_ms)
{
	((void)(p_dev));
	usleep_range(MS_TO_US(delay_ms), MS_TO_US(delay_ms) + 100);
	return VL53LB_ERROR_NONE;
}

uint8_t vl53lb_wait_us(vl53lb_configuration_t *p_dev, uint32_t delay_us)
{
	((void)(p_dev));
	usleep_range(delay_us, delay_us + 100);
	return VL53LB_ERROR_NONE;
}

uint8_t vl53lb_write_gpio(vl53lb_configuration_t *p_dev, uint8_t num, uint8_t value)
{
	uint8_t ret = VL53LB_ERROR_INVALID_ARGUMENT;
	struct VL53LB_Dev *dev = container_of(p_dev, struct VL53LB_Dev, core_dev);
	struct vl53lb_drvdata *drvdata = container_of(dev, struct vl53lb_drvdata, dev);

	if (num == 2) {
		gpiod_set_value(drvdata->gpio_sync, value);
		vl53lb_wait_us(p_dev, 200);
		ret = VL53LB_ERROR_NONE;
	}
	return ret;
}

uint8_t vl53lb_read_gpio(vl53lb_configuration_t *p_dev, uint8_t num, uint8_t *p_value)
{
	((void)(p_dev));
	((void)(num));
	((void)(p_value));
	return VL53LB_ERROR_NOT_IMPLEMENTED;
}

uint8_t vl53lb_wait8_for(vl53lb_configuration_t *p_dev, uint16_t address, uint8_t value)
{
	uint8_t ret = VL53LB_ERROR_TIMEOUT;
	uint8_t reg_val;
	int count = 0;

	do {
		ret = vl53lb_read8(p_dev, address, &reg_val);
		if (ret != VL53LB_ERROR_NONE)
			return ret;
		count++;
	} while ((reg_val != value) && (count < MAX_COUNT));
	if (count < MAX_COUNT)
		ret = VL53LB_ERROR_NONE;

	return ret;
}

uint8_t vl53lb_wait8_for_bitmask(vl53lb_configuration_t *p_dev, uint16_t address, uint8_t value,
				 uint8_t mask)
{
	uint8_t ret = VL53LB_ERROR_TIMEOUT;
	uint8_t reg_val;
	int count = 0;

	do {
		ret = vl53lb_read8(p_dev, address, &reg_val);
		if (ret != VL53LB_ERROR_NONE)
			return ret;
		count++;
	} while (((reg_val & mask) != value) && (count < MAX_COUNT));
	if (count < MAX_COUNT)
		ret = VL53LB_ERROR_NONE;

	return ret;
}
