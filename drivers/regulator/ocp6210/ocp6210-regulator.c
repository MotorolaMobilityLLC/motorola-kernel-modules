// SPDX-License-Identifier: GPL-2.0+
/*
 * ocp6210, Multi-Output Regulators
 * Copyright (C) 2026  Motorola Mobility LLC,
 */

#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/version.h>
#include "ocp6210-regulator.h"

static int ldo_chipid = -1;
static int ocp6210_debug = 0;
module_param(ocp6210_debug,int, 0644);

enum ocp6210_regulators {
  OCP6210_REGULATOR_LDO1 = 0,
  OCP6210_REGULATOR_LDO2,
  OCP6210_REGULATOR_LDO3,
  OCP6210_REGULATOR_LDO4,
  OCP6210_MAX_REGULATORS,
};

struct ocp6210 {
  struct device *dev;
  struct regmap *regmap;
  struct regulator_desc *rdesc[OCP6210_MAX_REGULATORS];
  struct regulator_dev *rdev[OCP6210_MAX_REGULATORS];
  int chip_cs_pin;
  int chip_vin1_pin;
  int init_value;
  bool shutdown_ldo;
};

struct ocp6210_evt_sta {
  unsigned int sreg;
};

static const struct ocp6210_evt_sta ocp6210_status_reg = { OCP6210_LDO_EN };

static const struct regmap_range ocp6210_writeable_ranges[] = {
  /* Do not let useless register writeable */
  regmap_reg_range(OCP6210_CURRENT_LIMITSEL, OCP6210_SEQ_STATUS),
};

static const struct regmap_range ocp6210_readable_ranges[] = {
  regmap_reg_range(OCP6210_CHIP_REV, OCP6210_SEQ_STATUS),
};

static const struct regmap_range ocp6210_volatile_ranges[] = {
  regmap_reg_range(OCP6210_CURRENT_LIMITSEL, OCP6210_SEQ_STATUS),
};

static const struct regmap_access_table ocp6210_writeable_table = {
  .yes_ranges	= ocp6210_writeable_ranges,
  .n_yes_ranges	= ARRAY_SIZE(ocp6210_writeable_ranges),
};

static const struct regmap_access_table ocp6210_readable_table = {
  .yes_ranges	= ocp6210_readable_ranges,
  .n_yes_ranges	= ARRAY_SIZE(ocp6210_readable_ranges),
};

static const struct regmap_access_table ocp6210_volatile_table = {
  .yes_ranges	= ocp6210_volatile_ranges,
  .n_yes_ranges	= ARRAY_SIZE(ocp6210_volatile_ranges),
};

static const struct regmap_config ocp6210_regmap_config = {
  .reg_bits = 8,
  .val_bits = 8,
  .max_register = OCP6210_SEQ_STATUS,
  .wr_table = &ocp6210_writeable_table,
  .rd_table = &ocp6210_readable_table,
  .volatile_table = &ocp6210_volatile_table,
};

static int ocp6210_get_current_limit(struct regulator_dev *rdev)
{
  struct ocp6210 *chip = rdev_get_drvdata(rdev);
  uint8_t reg_dump[OCP6210_REG_NUM];
  uint8_t reg_idx;
  unsigned int val = 0;
  if(chip)
  {
    if(ocp6210_debug)
    {
      dev_info(chip->dev, "************ start dump ocp6210 register ************\n");
      dev_info(chip->dev, "register name =%s \n",rdev->desc->name);
      dev_info(chip->dev, "register 0x00:      chip version\n");
      dev_info(chip->dev, "register 0x01:      LDO CL\n");
      dev_info(chip->dev, "register 0x03~0x06: LDO1~LDO4 OUT Voltage\n");
      dev_info(chip->dev, "register 0x0e:      Bit[3:0] LDO4~LDO1 EN\n");

      for (reg_idx = 0; reg_idx < OCP6210_REG_NUM; reg_idx++) {
        regmap_read(chip->regmap, reg_idx, &val);
        reg_dump[reg_idx] = val;
        dev_info(chip->dev, "Reg[0x%02x] = 0x%x", reg_idx, reg_dump[reg_idx]);
      }
      dev_info(chip->dev, "************ end dump ocp6210 register ************\n");
    }
    else
    {
      dev_info(chip->dev, "************ dump ocp6210 register disabled************\n");
    }
  }
  else
  {
    dev_err(&rdev->dev, "************ dump ocp6210 registers failed ************\n");
    return -ENOMEM;
  }
  return 0;
}

static int ocp6210_get_status(struct regulator_dev * rdev)
{
  struct ocp6210 *chip = rdev_get_drvdata(rdev);
  int ret, id = rdev_get_id(rdev);
  unsigned int status = 0;

  if(chip)
  {
    ret = regulator_is_enabled_regmap(rdev);
    if (ret < 0) {
      dev_err(chip->dev, "Failed to read enable register(%d)\n", ret);
      return ret;
    }

    if (!ret)
      return REGULATOR_STATUS_OFF;

    ret = ocp6210_get_current_limit(rdev);

    if(ret < 0)
    {
      dev_err(chip->dev, "Failed to get current limit(%d)\n", ret);
      return ret;
    }

    ret = regmap_read(chip->regmap, ocp6210_status_reg.sreg, &status);
    if (ret < 0) {
      dev_err(chip->dev, "Failed to read status register(%d)\n", ret);
      return ret;
    }

    if (status & (0x01ul << id)) {
      return REGULATOR_STATUS_ON;
    } else {
      return REGULATOR_STATUS_OFF;
    }
  }
  else
  {
    dev_err(&rdev->dev, "************ ocp6210 get status failed ************\n");
    return -ENOMEM;
  }
}

static const struct regulator_ops ocp6210_regl_ops = {
  .enable = regulator_enable_regmap,
  .disable = regulator_disable_regmap,
  .is_enabled = regulator_is_enabled_regmap,
  .list_voltage = regulator_list_voltage_linear,
  .map_voltage = regulator_map_voltage_linear,
  .get_voltage_sel = regulator_get_voltage_sel_regmap,
  .set_voltage_sel = regulator_set_voltage_sel_regmap,
  .get_status = ocp6210_get_status,
  .get_current_limit = ocp6210_get_current_limit,
};

static int ocp6210_of_parse_cb(struct device_node *np, const struct regulator_desc *desc,
                               struct regulator_config *config)
{
  int ena_gpio;

  ena_gpio = of_get_named_gpio(np, "enable-gpios", 0);
  if (gpio_is_valid(ena_gpio))
    config->ena_gpiod = gpio_to_desc(ena_gpio);

  return 0;
}

#define OCP6210_REGL_DESC(_id, _name, _s_name, _min, _step)       \
  [OCP6210_REGULATOR_##_id] = {                             \
    .name = #_name,                                    \
    .supply_name = _s_name,                            \
    .id = OCP6210_REGULATOR_##_id,                    \
    .of_match = of_match_ptr(#_name),                  \
    .of_parse_cb = ocp6210_of_parse_cb,               \
    .ops = &ocp6210_regl_ops,                         \
    .regulators_node = of_match_ptr("regulators"),     \
    .n_voltages = OCP6210_N_VOLTAGES,                  \
    .min_uV = _min,                                    \
    .uV_step = _step,                                  \
    .linear_min_sel = 0,                               \
    .vsel_mask = OCP6210_VSEL_MASK,                   \
    .vsel_reg = OCP6210_##_id##_VSEL,                 \
    .enable_reg = OCP6210_LDO_EN,       \
    .enable_mask = BIT(OCP6210_REGULATOR_##_id),      \
    .type = REGULATOR_VOLTAGE,                         \
    .owner = THIS_MODULE,                              \
  }

static struct regulator_desc ocp6210_regls_desc[OCP6210_MAX_REGULATORS] = {
  OCP6210_REGL_DESC(LDO1, ldo1, "vin1", 600000, 6000),
  OCP6210_REGL_DESC(LDO2, ldo2, "vin1", 600000, 6000),
  OCP6210_REGL_DESC(LDO3, ldo3, "vin2", 1200000, 12500),
  OCP6210_REGL_DESC(LDO4, ldo4, "vin2", 1200000, 12500),
};

static int ocp6210_regulator_init(struct ocp6210 *chip)
{
  struct regulator_config config = { };
  struct regulator_desc *rdesc;
  u8 vsel_range[1];
  int id, ret = 0;
  const unsigned int ldo_regs[OCP6210_MAX_REGULATORS] = {
    OCP6210_LDO1_VOUT,
    OCP6210_LDO2_VOUT,
    OCP6210_LDO3_VOUT,
    OCP6210_LDO4_VOUT,
  };

  const unsigned int initial_voltage[OCP6210_MAX_REGULATORS] = {
    0x64,//LDO1 DVDD 1.2V
    0x64,//LDO2 DVDD 1.2V
    0x80,//LDO3 AVDD 2.8V
    0x80,//LDO4 AVDD 2.8V
  };

  /*Disable all ldo output by default*/
  ret = regmap_write(chip->regmap, OCP6210_LDO_EN, chip->init_value);
  if (ret < 0) {
    dev_err(chip->dev, "Disable all LDO output failed!!!\n");
    return ret;
  }
  /* Enable all ldo discharge by default */
  ret = regmap_write(chip->regmap, OCP6210_DISCHARGE_RESISTORS, 0x8f);
  if (ret < 0) {
    dev_err(chip->dev, "Enable LDO discharge failed!!!\n");
    return ret;
  }
  for (id = 0; id < OCP6210_MAX_REGULATORS; id++) {
    chip->rdesc[id] = &ocp6210_regls_desc[id];
    rdesc = chip->rdesc[id];
    config.regmap = chip->regmap;
    config.dev = chip->dev;
    config.driver_data = chip;

    ret = regmap_bulk_read(chip->regmap, ldo_regs[id], vsel_range, 1);
    dev_dbg(chip->dev, "ocp6210_regulator_init: LDO%d, default value:0x%x", (id+1), vsel_range[0]);
    if (ret < 0) {
      dev_err(chip->dev, "Failed to read the ldo register\n");
      return ret;
    }

    ret = regmap_write(chip->regmap, ldo_regs[id], initial_voltage[id]);
    if (ret < 0) {
      dev_err(chip->dev, "Failed to write inital voltage register\n");
      return ret;
    }
    dev_dbg(chip->dev, "ocp6210_regulator_init: LDO%d, initial value:0x%x", (id+1),
            initial_voltage[id]);

    chip->rdev[id] = devm_regulator_register(chip->dev, rdesc, &config);
    if (IS_ERR(chip->rdev[id])) {
      ret = PTR_ERR(chip->rdev[id]);
      dev_err(chip->dev, "Failed to register regulator(%s):%d\n", chip->rdesc[id]->name, ret);
      return ret;
    }
  }

  return 0;
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 30))
static int ocp6210_i2c_probe(struct i2c_client *client)
#else
static int ocp6210_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
#endif
{
  struct device *dev = &client->dev;
  struct ocp6210 *chip;
  int error, cs_gpio, vin1_gpio, ret, i, value;
  int retry = 2;

  /* Set all register to initial value when probe driver to avoid register value was modified.
  */
  const unsigned int initial_register[5][2] = {
    {OCP6210_CURRENT_LIMITSEL, 	0x00},
    {OCP6210_DISCHARGE_RESISTORS, 	0x00},
    {OCP6210_LDO1_LDO2_SEQ, 	0x00},
    {OCP6210_LDO3_LDO4_SEQ, 	0x00},
    {OCP6210_SEQ_STATUS, 		0x00},
  };
  chip = devm_kzalloc(dev, sizeof(struct ocp6210), GFP_KERNEL);
  if (!chip) {
    dev_err(dev, "ocp6210_i2c_probe Memory error...\n");
    return -ENOMEM;
  }

  dev_info(dev, "ocp6210_i2c_probe Enter...\n");

  cs_gpio = of_get_named_gpio(dev->of_node, "cs-gpios", 0);
  if (cs_gpio > 0) {
    if (!gpio_is_valid(cs_gpio)) {
      dev_err(dev, "Invalid chip select pin\n");
      return -EPERM;
    }

    ret = devm_gpio_request_one(dev, cs_gpio, GPIOF_OUT_INIT_HIGH, "ocp6210_cs_pin");
    if (ret) {
      dev_err(dev, "GPIO(%d) request failed(%d)\n", cs_gpio, ret);
      return ret;
    }

    chip->chip_cs_pin = cs_gpio;
  }

  dev_info(dev, "ocp6210_i2c_probe cs_gpio:%d...\n", cs_gpio);

  vin1_gpio = of_get_named_gpio(dev->of_node, "vin1-gpios", 0);
  if (vin1_gpio > 0) {
    if (!gpio_is_valid(vin1_gpio)) {
      dev_err(dev, "Invalid vin1 select pin\n");
      return -EPERM;
    }

    ret = devm_gpio_request_one(dev, vin1_gpio, GPIOF_OUT_INIT_HIGH, "ocp6210_vin1_pin");
    if (ret) {
      dev_err(dev, "GPIO(%d) request failed(%d)\n", vin1_gpio, ret);
      return ret;
    }

    chip->chip_vin1_pin = vin1_gpio;
    dev_info(dev, "ocp6210_i2c_probe vin1_gpio:%d...\n", vin1_gpio);
  }

  if (of_property_read_u32(dev->of_node, "init-value", &value) < 0) {
    dev_info(dev, "ocp6210_i2c_probe no init_value, use default 0x0\n");
    value = 0x0;
  }
  chip->init_value = value;
  dev_info(dev, "ocp6210_i2c_probe init_value:%d...\n", value);
  chip->shutdown_ldo = of_property_read_bool(dev->of_node, "shutdown-ldo");

  mdelay(10);

  i2c_set_clientdata(client, chip);
  chip->dev = dev;
  chip->regmap = devm_regmap_init_i2c(client, &ocp6210_regmap_config);
  if (IS_ERR(chip->regmap)) {
    error = PTR_ERR(chip->regmap);
    dev_err(dev, "Failed to allocate register map: %d\n", error);
    return error;
  }

  do {
    ret = regmap_read(chip->regmap, OCP6210_CHIP_REV, &ldo_chipid);
    if (ldo_chipid == OCP6210B_ID || ldo_chipid == AWP37014_ID) {
      dev_info(chip->dev, "read chip id success!\n");
      break;
    }
    retry--;
  } while (retry > 0);

  if (ret < 0 ) {
    dev_err(chip->dev, "Failed to read CHIP ID:0x%x, ret:%d\n", ldo_chipid, ret);
    ret = -ENODEV;
    return ret;
  } else {
    if (ldo_chipid == AWP37014_ID) {
      dev_info(chip->dev, "AWP37014 CHIP ID matched!\n");
    } else if (ldo_chipid == OCP6210B_ID) {
      ret = regmap_read(chip->regmap, OCP6210_ID_REG, &ldo_chipid);
      if(ldo_chipid == OCP6210_ID2) {
        dev_info(chip->dev, "OCP6210 CHIP ID matched!\n");
      } else {
        dev_err(chip->dev, "Failed to read OCP6210 ID:0x%x, ret:%d\n", ldo_chipid, ret);
        ret = -ENODEV;
        return ret;
      }
    } else {
      dev_err(chip->dev, "Failed to read other CHIP ID:0x%x, ret:%d\n", ldo_chipid, ret);
      ret = -ENODEV;
      return ret;
    }
  }

  for (i = 0; i < 5; i++) {
    ret = regmap_write(chip->regmap, initial_register[i][0], initial_register[i][1]);
    if (ret < 0) {
      dev_err(chip->dev,"Failed to write register: 0x%x, value: 0x%x \n", initial_register[i][0],
              initial_register[i][1]);
    }

    dev_dbg(chip->dev, "Success to write register: 0x%x, value: 0x%x \n", initial_register[i][0],
            initial_register[i][1]);
  }

  ret = ocp6210_regulator_init(chip);
  if (ret < 0) {
    dev_err(chip->dev, "Failed to init regulator(%d)\n", ret);
    return ret;
  }

  dev_info(chip->dev, "ocp6210_i2c_probe Exit...\n");

  return ret;
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 1, 0))
static void ocp6210_i2c_remove(struct i2c_client *client)
{
  struct ocp6210 *chip = i2c_get_clientdata(client);
  struct gpio_desc *desc;
  int ret = 0;

  if(chip)
  {
    if (chip->chip_cs_pin > 0) {
      desc = gpio_to_desc(chip->chip_cs_pin);
      ret = gpiod_direction_output_raw(desc, GPIOF_OUT_INIT_LOW);
      if (ret) {
        dev_err(chip->dev, "ocp6210_i2c_remove cs-pin output %d\n", ret);
        return;
      }
    }

    if (chip->chip_vin1_pin > 0) {
      desc = gpio_to_desc(chip->chip_vin1_pin);
      ret = gpiod_direction_output_raw(desc, GPIOF_OUT_INIT_LOW);
      if (ret) {
        dev_err(chip->dev, "ocp6210_i2c_remove vin1-pin output %d\n", ret);
        return;
      }
    }
  }
}
#else
static int ocp6210_i2c_remove(struct i2c_client *client)
{
  struct ocp6210 *chip = i2c_get_clientdata(client);
  struct gpio_desc *desc;
  int ret = 0;

  if (chip->chip_cs_pin > 0) {
    desc = gpio_to_desc(chip->chip_cs_pin);
    ret = gpiod_direction_output_raw(desc, GPIOF_INIT_LOW);
    if (ret) {
      dev_err(chip->dev, "ocp6210_i2c_remove cs-pin output %d\n", ret);
      return ret;
    }
  }

  if (chip->chip_vin1_pin > 0) {
    desc = gpio_to_desc(chip->chip_vin1_pin);
    ret = gpiod_direction_output_raw(desc, GPIOF_INIT_LOW);
    if (ret) {
      dev_err(chip->dev, "ocp6210_i2c_remove vin1-pin output %d\n", ret);
      return ret;
    }
  }

  return ret;
}
#endif

static void ocp6210_i2c_shutdown(struct i2c_client *client)
{
  struct ocp6210 *chip = i2c_get_clientdata(client);
  unsigned int val = 0;

  if (chip) {
    if (chip->shutdown_ldo) {
      regmap_read(chip->regmap, OCP6210_LDO_EN, &val);
      /* Disable AVDD1 when shutdown to meet device SPEC and avoid current leak */
      regmap_write(chip->regmap, OCP6210_LDO_EN, val & ~(1<<2));
      dev_info(chip->dev, "ocp6210_i2c_shutdown");
    }
    regmap_write(chip->regmap, OCP6210_LDO_EN, 0);
    dev_err(chip->dev, "ocp6210_i2c_shutdown force disable all LDOs");
  }
}

static const struct i2c_device_id ocp6210_i2c_id[] = {
  {"ocp6210", 0},
  {},
};
MODULE_DEVICE_TABLE(i2c, ocp6210_i2c_id);

static struct i2c_driver ocp6210_regulator_driver = {
  .driver = {
    .name = "ocp6210-regulator",
  },
  .probe = ocp6210_i2c_probe,
  .remove = ocp6210_i2c_remove,
  .shutdown = ocp6210_i2c_shutdown,
  .id_table = ocp6210_i2c_id,
};

module_i2c_driver(ocp6210_regulator_driver);

MODULE_AUTHOR("Chen Zhiming <chenzm8@motorola.com>");
MODULE_DESCRIPTION("OCP6210 regulator driver");
MODULE_LICENSE("GPL");
