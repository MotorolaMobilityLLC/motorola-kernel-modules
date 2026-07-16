// SPDX-License-Identifier: GPL-2.0-only
//
// Motorola camera custom output regulator driver
//
// Copyright (c) 2026, Motorola Mobility LLC. All rights reserved.

#include <linux/module.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regmap.h>

/* Vibrator-LDO register definitions */
#define QPNP_VIB_LDO_REG_STATUS1	0x08
#define QPNP_VIB_LDO_VREG_READY		BIT(7)

#define QPNP_VIB_LDO_REG_VSET_LB	0x40

#define QPNP_VIB_LDO_REG_EN_CTL		0x46
#define QPNP_VIB_LDO_EN			BIT(7)

/* Vibrator-LDO voltage settings */
#define QPNP_VIB_LDO_VMIN_UV		1504000
#define QPNP_VIB_LDO_VMAX_UV		3544000
#define QPNP_VIB_LDO_VOLT_STEP_UV	8000

/*
 * Define vibration periods: default(5sec), min(50ms), max(15sec) and
 * overdrive(30ms).
 */
#define QPNP_VIB_MIN_PLAY_MS		50
#define QPNP_VIB_PLAY_MS		5000
#define QPNP_VIB_MAX_PLAY_MS		15000
#define QPNP_VIB_OVERDRIVE_PLAY_MS	30

enum mot_cam_custom_regulators {
  MOT_CAM_CUS_REGULATOR_LDO1 = 0,
  MOT_CAM_CUS_MAX_REGULATORS,
};

struct mot_cam_custom_regulator {
  struct device *dev;
  struct platform_device *pdev;
  struct regmap *regmap;
  struct regulator_desc *rdesc[1];
  struct regulator_dev *rdev[1];
  struct device_node *node;
  u32 base;
  u16 ldo_sel;
  u16 vib_enabled;
};

static int mot_cam_custom_regulator_set_voltage(struct regulator_dev *rdev, unsigned sel)
{
  struct mot_cam_custom_regulator *chip = rdev_get_drvdata(rdev);
  u32 new_mV;
  u8 reg[2];
  int ret;

  if (chip->ldo_sel == sel)
    return 0;

  new_mV = (rdev->desc->min_uV + (sel * rdev->desc->uV_step)) / 1000;
  reg[0] = new_mV & 0xff;
  reg[1] = (new_mV & 0xff00) >> 8;
  ret = regmap_bulk_write(chip->regmap, rdev->desc->vsel_reg, reg, 2);
  if (ret < 0) {
    dev_err(&rdev->dev, "regmap write failed, ret=%d\n", ret);
    return ret;
  }

  chip->ldo_sel = sel;
  dev_dbg(&rdev->dev, "set voltage selector-%d\n", sel);

  return ret;
}

static int mot_cam_custom_regulator_get_voltage(struct regulator_dev *rdev)
{
  struct mot_cam_custom_regulator *chip = rdev_get_drvdata(rdev);
  int cur_uV;
  u8 reg[2];
  int ret;

  ret = regmap_bulk_read(chip->regmap, rdev->desc->vsel_reg, reg, 2);
  if (ret < 0) {
    pr_err("regmap read failed, ret=%d\n", ret);
    return ret;
  }

  dev_dbg(&rdev->dev, "get voltage from addr=0x%2x, reg[0]:%d, reg[1]:%d\n",
  rdev->desc->vsel_reg, reg[0], reg[1]);

  cur_uV = ((reg[1] & 0xff) << 8) + (reg[0] & 0xff);
  cur_uV *= 1000;

  if(cur_uV < QPNP_VIB_LDO_VMIN_UV)
    cur_uV = QPNP_VIB_LDO_VMIN_UV;
  else if(cur_uV > QPNP_VIB_LDO_VMAX_UV)
    cur_uV = QPNP_VIB_LDO_VMAX_UV;

  ret = (cur_uV - rdev->desc->min_uV) / rdev->desc->uV_step;

  dev_dbg(&rdev->dev, "get voltage selector-%d\n", ret);
  return ret;
}

static const struct regulator_ops mot_cam_custom_reg_ops = {
  .enable = regulator_enable_regmap,
  .disable = regulator_disable_regmap,
  .is_enabled = regulator_is_enabled_regmap,
  .list_voltage = regulator_list_voltage_linear,
  .map_voltage = regulator_map_voltage_linear,
  .get_voltage_sel = mot_cam_custom_regulator_get_voltage,
  .set_voltage_sel = mot_cam_custom_regulator_set_voltage,
};

#define MOT_CAM_CUS_REGL_DESC(_id, _name, _s_name, _min, _step)       \
  [MOT_CAM_CUS_REGULATOR_##_id] = {                             \
    .name = #_name,                                    \
    .supply_name = _s_name,                            \
    .id = MOT_CAM_CUS_REGULATOR_##_id,                    \
    .of_match = of_match_ptr(#_name),                  \
    .ops = &mot_cam_custom_reg_ops,                         \
    .regulators_node = of_match_ptr("regulators"),     \
    .n_voltages = 256,                  \
    .min_uV = _min,                                    \
    .uV_step = _step,                                  \
    .linear_min_sel = 0,                               \
    .vsel_mask = 0xFF,                     \
    .enable_mask = BIT(7),                             \
    .type = REGULATOR_VOLTAGE,                         \
    .owner = THIS_MODULE,                              \
  }

static struct regulator_desc mot_cam_cus_regls_desc[1] = {
  MOT_CAM_CUS_REGL_DESC(LDO1, ldo1, "vin1", 1504000, 8000),
};

static int mot_cam_custom_regulator_hw_init(struct mot_cam_custom_regulator *chip)
{
  int ret = 0;
  struct regulator_init_data *init_data;
  struct regulator_config config = {};
  struct regulator_desc *rdesc;
  struct device_node *node;

  // Initial voltage 2.8V (2800mV = 0x0AF0 -> LSB=0xF0, MSB=0x0A)
  const u8 initial_voltage[2] = {
    0xF0,
    0x0A,
  };

  mot_cam_cus_regls_desc[0].enable_reg = chip->base + QPNP_VIB_LDO_REG_EN_CTL;
  mot_cam_cus_regls_desc[0].vsel_reg = chip->base + QPNP_VIB_LDO_REG_VSET_LB;

  chip->rdesc[0] = &mot_cam_cus_regls_desc[0];

  node = chip->node;
  rdesc = chip->rdesc[0];

  init_data = of_get_regulator_init_data(chip->dev, node, rdesc);
  if (!init_data) {
    dev_err(chip->dev, "Failed to get regulator_init_data\n");
    return -ENOMEM;
  }

  ret = regmap_bulk_write(chip->regmap, rdesc->vsel_reg, initial_voltage, 2);
  if(ret < 0) {
    dev_err(chip->dev, "Initial voltage failed: %d\n", ret);
    return ret;
  }

  config.regmap = chip->regmap;
  config.dev = chip->dev;
  config.init_data = init_data;
  config.driver_data = chip;
  config.of_node = node;

  chip->rdev[0] = devm_regulator_register(chip->dev, rdesc, &config);
  if (IS_ERR(chip->rdev[0])) {
    ret = PTR_ERR(chip->rdev[0]);
    dev_err(chip->dev, "not able to register vbus reg %d\n", ret);
    return ret;
  }

  return ret;
}

static int mot_cam_custom_regulator_probe(struct platform_device *pdev)
{
  struct device_node *node;
  struct mot_cam_custom_regulator *chip;
  int ret;

  dev_info(&pdev->dev, "mot_cam_custom_regulator probe enter\n");

  node = pdev->dev.of_node;
  if(!node) {
    dev_err(&pdev->dev, "No nodes defined\n");
    return -ENODEV;
  }

  chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
  if (!chip)
    return -ENOMEM;

  ret = of_property_read_u32(node, "reg", &chip->base);
  if (ret < 0) {
    dev_err(&pdev->dev, "no base address found\n");
    return ret;
  }

  chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
  if (!chip->regmap) {
    dev_err(&pdev->dev, "Failed to get regmap\n");
    return -ENOENT;
  }

  chip->dev = &pdev->dev;
  chip->pdev = pdev;
  chip->node = node;

  platform_set_drvdata(pdev, chip);

  ret = mot_cam_custom_regulator_hw_init(chip);
  if (ret < 0) {
    dev_err(chip->dev, "Failed to initialize mot_cam_custom_regulator ret=%d\n", ret);
    return -ENODEV;
  }

  dev_info(chip->dev, "mot_cam_custom_regulator probe exit\n");

  return 0;
}

static void mot_cam_custom_regulator_remove(struct platform_device *pdev)
{
  platform_set_drvdata(pdev, NULL);

}

static void mot_cam_custom_regulator_shutdown(struct platform_device *pdev)
{
  struct mot_cam_custom_regulator *chip = dev_get_drvdata(&pdev->dev);

  if (chip) {
    regmap_write(chip->regmap, chip->base + QPNP_VIB_LDO_REG_EN_CTL, 0);
  }
}

static const struct of_device_id mot_cam_custom_regulator_match[] = {
  { .compatible = "mot,cam_custom_regulator", },
  { },
};
MODULE_DEVICE_TABLE(of, mot_cam_custom_regulator_match);

static struct platform_driver mot_cam_custom_regulator_driver = {
  .driver   = {
    .name     = "mot-cam-custom-regulator",
    .of_match_table = mot_cam_custom_regulator_match,
  },
  .probe    = mot_cam_custom_regulator_probe,
  .remove   = mot_cam_custom_regulator_remove,
  .shutdown = mot_cam_custom_regulator_shutdown,
};
module_platform_driver(mot_cam_custom_regulator_driver);

MODULE_AUTHOR("Chen Zhiming <chenzm8@motorola.com>");
MODULE_DESCRIPTION("Mot CAM custom regulator driver");
MODULE_LICENSE("GPL v2");
