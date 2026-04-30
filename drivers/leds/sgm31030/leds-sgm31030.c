// SPDX-License-Identifier: GPL-2.0+
// Driver for SGM31030 3-channel LED driver

#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/delay.h>
#include <linux/version.h>

#define SGM31030_MAX_LEDS 3
#define SGM31030_I2C_ADDR 0x32

/* Register Map */
#define SGM31030_REG_CHIP_ID		0x00
#define SGM31030_REG_GCR		    0x01	/* Global Control */
#define SGM31030_REG_LED_MODE		0x02	/* LED Mode Configuration */
#define SGM31030_REG_LED1_FADE		0x03
#define SGM31030_REG_LED2_FADE		0x04
#define SGM31030_REG_LED3_FADE		0x05
#define SGM31030_REG_GCC		    0x06	/* Global Current Control */
#define SGM31030_REG_PWM_FREQ		0x07	/* PWM Frequency Config */
#define SGM31030_REG_LED1_PWM		0x08
#define SGM31030_REG_LED2_PWM		0x09
#define SGM31030_REG_LED3_PWM		0x0a
#define SGM31030_REG_COL1_ILED1		0x0b
#define SGM31030_REG_COL1_ILED2		0x0c
#define SGM31030_REG_COL1_ILED3		0x0d
#define SGM31030_REG_COL2_ILED1		0x0e
#define SGM31030_REG_COL2_ILED2		0x0f
#define SGM31030_REG_COL2_ILED3		0x10
#define SGM31030_REG_COL3_ILED1		0x11
#define SGM31030_REG_COL3_ILED2		0x12
#define SGM31030_REG_COL3_ILED3		0x13
#define SGM31030_REG_COL4_ILED1		0x14
#define SGM31030_REG_COL4_ILED2		0x15
#define SGM31030_REG_COL4_ILED3		0x16
#define SGM31030_REG_PAT_TMR1		0x17
#define SGM31030_REG_PAT_TMR2		0x18
#define SGM31030_REG_PAT_TMR3		0x19
#define SGM31030_REG_PAT_CTRL1		0x1a
#define SGM31030_REG_PAT_CTRL2		0x1b
#define SGM31030_REG_PAT_CTRL3		0x1c
#define SGM31030_REG_PAT_GAM		0x1d
#define SGM31030_REG_PAT_STAT		0x1e
#define SGM31030_REG_COLOR_UPDATE	0x1f
#define SGM31030_REG_PWM_UPDATE		0x20
#define SGM31030_REG_PAT_UPDATE		0x21
#define SGM31030_REG_RESET		    0x30

/* Register Bit Definitions */
//reg 01
#define SGM31030_GCR_CHIPEN		    BIT(5)
#define SGM31030_GCR_ECOMODE		BIT(4)
#define SGM31030_GCR_PFS			BIT(3)
#define SGM31030_GCR_LED3_EN		BIT(2)
#define SGM31030_GCR_LED2_EN		BIT(1)
#define SGM31030_GCR_LED1_EN		BIT(0)

//reg02
#define SGM31030_LED3_MODE_MASK		BIT(5) | BIT(4)
#define SGM31030_LED2_MODE_MASK		BIT(3) | BIT(2)
#define SGM31030_LED1_MODE_MASK		BIT(1) | BIT(0)


//reg06
#define SGM31030_GCC_LCAI		BIT(6)
#define SGM31030_GCC_MASK		0x3f

#define SGM31030_FADE_IN_EN		BIT(1)
#define SGM31030_FADE_OUT_EN	BIT(2)

#define SGM31030_RESET_VAL		0x00

#define SGM31030_MAX_REG		0x30
#define SGM31030_CHIP_ID_VAL		0x03

/* Default timing values */
#define SGM31030_DEFAULT_RISE_TIME	0x02	/* 0.32s */
#define SGM31030_DEFAULT_HOLD_TIME	0x02	/* 0.32s */
#define SGM31030_DEFAULT_FALL_TIME	0x02	/* 0.32s */
#define SGM31030_DEFAULT_OFF_TIME	0x01	/* 0.16s */
#define SGM31030_DEFAULT_PULSE_TIME	0x01	/* 0.16s */

struct sgm31030;

struct sgm31030_led {
	struct sgm31030 *chip;
	struct led_classdev cdev;
	u32 num;			/* LED channel number (0-2) */
	unsigned int default_brightness;	/* Default brightness */
	bool pattern_mode;		/* Use pattern mode for breathing */
};

struct sgm31030 {
	struct mutex mutex;		/* Held when writing to registers */
	struct regulator *vcc_regulator;
	struct i2c_client *client;
	struct sgm31030_led leds[SGM31030_MAX_LEDS];
	struct regmap *regmap;
	int num_leds;
	bool enabled;
	bool low_current_mode;		/* LCAI bit: 25mA(0) or 6.25mA(1) */
	u8 global_current;		/* GCC[5:0] value */
};


enum sgm31030_led_mode{
	SGM31030_PWM_CURRENT_MODE,
	SGM31030_PATTERN_MODE,
    SGM31030_CURRENT_MODE,
};


static int sgm31030_chip_init(struct sgm31030 *chip)
{
	int ret,i;
	u8 gcr_val, gcc_val;

	/* Configure global control: enable chip, no ECO mode, no PFS */
	gcr_val = SGM31030_GCR_CHIPEN;

	/* Enable all used LED channels */
	for (i = 0; i < chip->num_leds; i++) {
		gcr_val |= BIT(chip->leds[i].num);
	}

	ret = regmap_write(chip->regmap, SGM31030_REG_GCR, gcr_val);
	if (ret) {
		dev_err(&chip->client->dev, "Failed to enable chip: %d\n", ret);
		return ret;
	}

	/* Configure global current */
	gcc_val = (chip->low_current_mode ? SGM31030_GCC_LCAI : 0) |
		     (chip->global_current & SGM31030_GCC_MASK);
	ret = regmap_write(chip->regmap, SGM31030_REG_GCC, gcc_val);
	if (ret) {
		dev_err(&chip->client->dev, "Failed to set global current: %d\n", ret);
		return ret;
	}

	msleep(20); /* Wait for chip to stabilize */

	return 0;
}

static void sgm31030_chip_disable(struct sgm31030 *chip)
{
	int ret;

	if (!chip->enabled)
		return;

	/* Disable all LEDs and chip */
	regmap_write(chip->regmap, SGM31030_REG_GCR, 0);

	ret = regulator_disable(chip->vcc_regulator);
	if (ret) {
		dev_err(&chip->client->dev, "Failed to disable regulator: %d\n", ret);
		return;
	}

	chip->enabled = false;
}

static int sgm31030_chip_enable(struct sgm31030 *chip)
{
	int ret;

	if (chip->enabled)
		return 0;

	ret = regulator_enable(chip->vcc_regulator);
	if (ret) {
		dev_err(&chip->client->dev, "Failed to enable regulator: %d\n", ret);
		return ret;
	}
	chip->enabled = true;

	/* Wait for POR */
	msleep(1);

	ret = sgm31030_chip_init(chip);
	if (ret)
		sgm31030_chip_disable(chip);

	return ret;
}

static bool sgm31030_chip_in_use(struct sgm31030 *chip)
{
	int i;

	for (i = 0; i < chip->num_leds; i++)
		if (chip->leds[i].cdev.brightness)
			return true;

	return false;
}

static int sgm31030_set_pwm_brightness(struct sgm31030_led *led, int brightness)
{
	int ret;
	u8 pwm_reg;

	/* PWM value: 0-255, 255 = full duty cycle */
	pwm_reg = brightness;

	ret = regmap_write(led->chip->regmap,
			   SGM31030_REG_LED1_PWM + led->num, pwm_reg);
	if (ret)
		return ret;

	/* Trigger PWM update */
	ret = regmap_write(led->chip->regmap, SGM31030_REG_PWM_UPDATE, 0x00);
	if (ret)
		return ret;

	return 0;
}

static int sgm31030_set_current_brightness(struct sgm31030_led *led, int brightness)
{
	int ret;
	u8 current_reg;

	/* Scale brightness (0-255) to current (0-255) */
	current_reg = brightness;

	ret = regmap_write(led->chip->regmap,
			   SGM31030_REG_COL1_ILED1 + led->num, current_reg);
	if (ret)
		return ret;

	ret = regmap_write(led->chip->regmap, SGM31030_REG_COLOR_UPDATE, 0x00);
	if (ret)
		return ret;

	return 0;
}

static int sgm31030_set_led_enable(struct sgm31030_led *led, bool enable)
{
	int ret;

	ret = regmap_update_bits(led->chip->regmap, SGM31030_REG_GCR,
				 BIT(led->num), enable ? BIT(led->num) : 0);
	if (ret)
		return ret;

	return 0;
}

static int sgm31030_brightness_set(struct led_classdev *cdev,
				    enum led_brightness brightness)
{
	struct sgm31030_led *led = container_of(cdev, struct sgm31030_led, cdev);
	int ret;

	mutex_lock(&led->chip->mutex);

	if (sgm31030_chip_in_use(led->chip)) {
		ret = sgm31030_chip_enable(led->chip);
		if (ret)
			goto error;
	}

	if (brightness > 0) {
		/* Set brightness based on current mode */
		if (led->pattern_mode) {
			/* In pattern mode, brightness controls current level for color pattern 1 */
			ret = sgm31030_set_current_brightness(led, brightness);
		} else {
			ret = sgm31030_set_pwm_brightness(led, brightness);
		}
		if (ret)
			goto error;

		/* Enable the LED channel */
		ret = sgm31030_set_led_enable(led, true);
	} else {
		/* Disable the LED channel */
		ret = sgm31030_set_led_enable(led, false);
	}

	if (ret)
		goto error;

	if (!sgm31030_chip_in_use(led->chip))
		sgm31030_chip_disable(led->chip);

error:
	mutex_unlock(&led->chip->mutex);

	return ret;
}

// SGM31030 Pattern Mode 时间参数映射表
// 寄存器值 -> 实际时间（秒）
static const u16 sgm31030_time_values[] = {
    40,    160,   320,   480,   640,   960,   1280,  1920,
    2560,  3200,  3840,  5120,  6400,  7680,  8960,  10240
};

// 毫秒转寄存器值（向上取整）
static int sgm31030_ms_to_time_reg(unsigned int ms)
{
    u16 time_ms = ms;
    int i;

    for (i = 0; i < ARRAY_SIZE(sgm31030_time_values); i++) {
        if (time_ms <= sgm31030_time_values[i])
            return i;
    }
    return ARRAY_SIZE(sgm31030_time_values) - 1;
}

// 寄存器值转毫秒
__maybe_unused static unsigned int sgm31030_time_reg_to_ms(u8 reg)
{
    if (reg >= ARRAY_SIZE(sgm31030_time_values))
        return sgm31030_time_values[ARRAY_SIZE(sgm31030_time_values) - 1];
    return sgm31030_time_values[reg];
}

//配置 Pattern Mode 的呼吸效果
__maybe_unused static int sgm31030_configure_breath_pattern(struct sgm31030_led *led,
                                              unsigned int rise_ms,
                                              unsigned int hold_ms,
                                              unsigned int fall_ms,
                                              unsigned int off_ms)
{
    struct sgm31030 *chip = led->chip;
    u8 rise_reg, hold_reg, fall_reg, off_reg;
    int ret;

    /* 转换时间参数为寄存器值 */
    rise_reg = sgm31030_ms_to_time_reg(rise_ms);
    hold_reg = sgm31030_ms_to_time_reg(hold_ms);
    fall_reg = sgm31030_ms_to_time_reg(fall_ms);
    off_reg = sgm31030_ms_to_time_reg(off_ms);

    /* 设置 Pattern 定时器 */
    // PAT_TMR1: TRISE[7:4], TINITIAL[3:0] (初始延迟设为最小值)
    ret = regmap_write(chip->regmap, SGM31030_REG_PAT_TMR1,
                       (rise_reg << 4) | 0x00);
    if (ret)
        return ret;

    // PAT_TMR2: TFALL[7:4], THOLD[3:0]
    ret = regmap_write(chip->regmap, SGM31030_REG_PAT_TMR2,
                       (fall_reg << 4) | hold_reg);
    if (ret)
        return ret;

    // PAT_TMR3: TPULSE[7:4], TOFF[3:0] (脉冲间隔设为与 off 相同)
    ret = regmap_write(chip->regmap, SGM31030_REG_PAT_TMR3,
                       (off_reg << 4) | off_reg);
    if (ret)
        return ret;

    /* 配置颜色 Pattern 1（单色呼吸） */
    // 设置 LED 电流为最大值（由 brightness 控制实际亮度）
    ret = regmap_write(chip->regmap, SGM31030_REG_COL1_ILED1 + led->num,
                       led->cdev.brightness);
    if (ret)
        return ret;

    // 启用 Color Pattern 1
    ret = regmap_update_bits(chip->regmap, SGM31030_REG_PAT_CTRL1,
                             BIT(led->num), BIT(led->num));
    if (ret)
        return ret;

    // 设置循环次数为无限
    ret = regmap_update_bits(chip->regmap, SGM31030_REG_PAT_CTRL2,
                             0x03 << (led->num * 2), 0x00);
    if (ret)
        return ret;


    /* 切换到 Pattern Mode */
    ret = regmap_update_bits(chip->regmap, SGM31030_REG_LED_MODE,
                             0x03 << (led->num * 2),
                             SGM31030_PATTERN_MODE  << (led->num * 2));
    if (ret)
        return ret;

    /* 启用 LED 通道 */
    ret = regmap_update_bits(chip->regmap, SGM31030_REG_GCR,
                             BIT(led->num), BIT(led->num));

    // 触发 Pattern 更新
    ret = regmap_write(chip->regmap, SGM31030_REG_PAT_UPDATE, 0x00);
    if (ret)
        return ret;

    return ret;
}


static int sgm31030_probe_dt(struct sgm31030 *chip)
{
	struct device_node *np = dev_of_node(&chip->client->dev), *child;
	int count, ret = 0, i = 0;
	struct sgm31030_led *led;
	u32 reg;

	count = of_get_available_child_count(np);
	if (!count || count > SGM31030_MAX_LEDS)
		return -EINVAL;

    /* Parse global settings */
	if (of_property_read_bool(np, "sgm,low-current-mode"))
		chip->low_current_mode = true;
	
	if (of_property_read_u8(np, "sgm,global-current", &chip->global_current)) {
		chip->global_current = 63;	/* Default: full current */
	}
	chip->global_current = min_t(u8, chip->global_current, 63);

	for_each_available_child_of_node(np, child) {
		struct led_init_data init_data = {};

		ret = of_property_read_u32(child, "reg", &reg);
		if (ret || reg >= SGM31030_MAX_LEDS) {
			dev_err(&chip->client->dev,
				"Invalid LED reg property: %d\n", ret);
			count--;
			continue;
		}

		led = &chip->leds[i];
		led->num = reg;
		led->chip = chip;
		led->pattern_mode = of_property_read_bool(child, "sgm,pattern-mode");
		init_data.fwnode = of_fwnode_handle(child);

		/* Parse default brightness */
		if (!of_property_read_u32(child, "default-brightness",
					  &led->default_brightness)) {
			led->default_brightness = min_t(u32, led->default_brightness, 255);
			led->cdev.brightness = led->default_brightness;
		} else {
			led->cdev.brightness = 0;
		}

		led->cdev.brightness_set_blocking = sgm31030_brightness_set;
		//led->cdev.blink_set = sgm31030_blink_set;
		led->cdev.max_brightness = 255;

		ret = devm_led_classdev_register_ext(&chip->client->dev,
						     &led->cdev, &init_data);
		if (ret < 0) {
			of_node_put(child);
			dev_err(&chip->client->dev,
				"Failed to register LED %d: %d\n", led->num, ret);
			return ret;
		}

		dev_info(&chip->client->dev,
			 "Registered LED%d: %s\n",
			 led->num + 1,
			 led->pattern_mode ? " (pattern mode)" : "");
		
		i++;
	}

	if (!count)
		return -EINVAL;

	chip->num_leds = i;

	return 0;
}

static const struct regmap_config sgm31030_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM31030_MAX_REG,
};

static int sgm31030_probe(struct i2c_client *client)
{
	struct sgm31030 *chip;
	int ret, i;
	unsigned int chip_id;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	mutex_init(&chip->mutex);
	mutex_lock(&chip->mutex);

	chip->client = client;
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &sgm31030_regmap_config);
	if (IS_ERR(chip->regmap)) {
		ret = PTR_ERR(chip->regmap);
		dev_err(&client->dev, "Failed to allocate register map: %d\n", ret);
		goto error;
	}

	chip->vcc_regulator = devm_regulator_get(&client->dev, "vcc");
	ret = PTR_ERR_OR_ZERO(chip->vcc_regulator);
	if (ret) {
		if (ret != -EPROBE_DEFER)
			dev_err(&client->dev, "Failed to request regulator: %d\n", ret);
		goto error;
	}

	ret = regulator_enable(chip->vcc_regulator);
	if (ret) {
		dev_err(&client->dev, "Failed to enable regulator: %d\n", ret);
		goto error;
	}

	/* Wait for POR */
	msleep(1);

	ret = regmap_read(chip->regmap, SGM31030_REG_CHIP_ID, &chip_id);
	if (ret) {
		dev_err(&client->dev, "Failed to read chip ID: %d\n", ret);
		goto error_reg;
	}

	if (chip_id != SGM31030_CHIP_ID_VAL) {
		dev_err(&client->dev, "Chip reported wrong ID: 0x%02x\n", chip_id);
		ret = -ENODEV;
		goto error_reg;
	}

	dev_info(&client->dev, "Detected SGM31030 (revision 0x%02x)\n", chip_id);

	ret = sgm31030_probe_dt(chip);
	if (ret < 0)
		goto error_reg;

	/* Initialize chip with current settings */
	ret = sgm31030_chip_init(chip);
	if (ret)
		goto error_reg;

	/* Set initial brightness for each LED */
	for (i = 0; i < chip->num_leds; i++) {
		struct sgm31030_led *led = &chip->leds[i];

		if (led->cdev.brightness > 0) {
			if (led->pattern_mode)
				sgm31030_set_current_brightness(led, led->cdev.brightness);
			else
				sgm31030_set_pwm_brightness(led, led->cdev.brightness);
			
			sgm31030_set_led_enable(led, true);
		}
	}

	/* Disable chip if no LEDs are active */
	if (!sgm31030_chip_in_use(chip)) {
		sgm31030_chip_disable(chip);
	} else {
		chip->enabled = true;
	}

	mutex_unlock(&chip->mutex);

	dev_info(&client->dev, "SGM31030 driver probed successfully\n");

	return 0;

error_reg:
	regulator_disable(chip->vcc_regulator);

error:
	mutex_unlock(&chip->mutex);
	mutex_destroy(&chip->mutex);
	return ret;
}

#if (LINUX_VERSION_CODE < KERNEL_VERSION(6,11,0))
static int sgm31030_remove(struct i2c_client *client)
#else
static void sgm31030_remove(struct i2c_client *client)
#endif
{
	struct sgm31030 *chip = i2c_get_clientdata(client);

	sgm31030_chip_disable(chip);

	mutex_destroy(&chip->mutex);
#if (LINUX_VERSION_CODE < KERNEL_VERSION(6,11,0))
        return 0;
#endif
}

static const struct of_device_id sgm31030_match_table[] = {
	{ .compatible = "sgm,sgm31030" },
	{ /* sentinel */ }
};

MODULE_DEVICE_TABLE(of, sgm31030_match_table);

static struct i2c_driver sgm31030_driver = {
	.driver = {
		.name = "leds-sgm31030",
		.of_match_table = of_match_ptr(sgm31030_match_table),
	},
#if (LINUX_VERSION_CODE > KERNEL_VERSION(6, 3, 0))
	.probe = sgm31030_probe,
#else
	.probe_new = sgm31030_probe,
#endif
	.remove = sgm31030_remove,
};

module_i2c_driver(sgm31030_driver);

MODULE_AUTHOR("zhufan_wang");
MODULE_DESCRIPTION("SGM31030 3-channel LED driver");
MODULE_LICENSE("GPL v2");
