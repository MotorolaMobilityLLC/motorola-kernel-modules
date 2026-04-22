// SPDX-License-Identifier: GPL-2.0
#include "aw933xx.h"
#include "aw933xx_bin.h"
#include "aw933xx_reg.h"

#define AW933XX_DRIVER_VERSION "v0.9.0"
#define AW933XX_I2C_NAME "aw933xx_cap"
#define AW933XX_RW_RETRY_TIME_MIN (2000)
#define AW933XX_RW_RETRY_TIME_MAX (3000)

#define WEAR_OPEN_FILE "/data/aw933xx_wear_data.bin" // wear_open_data save flash
static struct mutex aw933xx_lock;

static const struct aw933xx_pm_info g_aw933xx_pm_info = {
	.resume_set_mode = AW933XX_ACTIVE_MODE,
	.suspend_set_mode = AW933XX_SLEEP_MODE,
	.shutdown_set_mode = AW933XX_SLEEP_MODE,
};

static const struct aw933xx_reg_list g_aw933xx_reg_list = {
	.reg_none_access = REG_NONE_ACCESS,
	.reg_rd_access = REG_RD_ACCESS,
	.reg_wd_access = REG_WR_ACCESS,
	.reg_perm = (struct aw933xx_reg_data *)&g_aw933xx_reg_access[0],
	.reg_num = ARRAY_SIZE(g_aw933xx_reg_access),
};

static const struct aw933xx_chip_mode_info g_aw933xx_chip_mode_info = {
	.active = AW933XX_ACTIVE_MODE,
	.pre_init_mode = AW933XX_SLEEP_MODE,
	.init_mode = AW933XX_ACTIVE_MODE,
};

static struct aw933xx_bin_info g_aw933xx_code_ram_info = {
	.bin_name = "aw933xx_code_ram.bin",
	.bin_data_ver = 0,
};

static struct aw933xx_bin_info g_aw933xx_reg_bin_info = {
	.bin_name = "aw933xx_reg.bin",
	.bin_data_ver = 0,
};

static const struct aw933xx_diff g_aw933xx_diff_info = {
	.diff0_reg = REG_DIFF_CH0,
	.diff_step = (REG_DIFF_CH1 - REG_DIFF_CH0),
	.rm_float = AW933XX_DATA_PROCESS_FACTOR};

static const struct aw933xx_para_info g_aw933xx_para_info = {
	.reg_arr = aw933xx_default_reg,
	.reg_arr_len = ARRAY_SIZE(aw933xx_default_reg),
};

static struct aw933xx_irq_cfg g_aw933xx_irq_cfg = {
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 12, 0))
	.flags = GPIOD_IN | GPIOD_OUT_HIGH,
#else
	.flags = GPIOF_DIR_IN | GPIOF_INIT_HIGH,
#endif
	.irq_flags = IRQF_TRIGGER_LOW | IRQF_ONESHOT,
	.handler = NULL,
	.thread_fn = NULL,
};

static int32_t awinic_i2c_write(struct i2c_client *i2c, uint8_t *tr_data, uint16_t len)
{
	struct i2c_msg msg;

	msg.addr = i2c->addr;
	msg.flags = 0;
	msg.len = len;
	msg.buf = tr_data;

	return i2c_transfer(i2c->adapter, &msg, 1);
}

static int32_t awinic_i2c_read(struct i2c_client *i2c, uint8_t *addr,
		uint8_t addr_len, uint8_t *data, uint16_t data_len)
{
	struct i2c_msg msg[2];

	msg[0].addr = i2c->addr;
	msg[0].flags = 0;
	msg[0].len = addr_len;
	msg[0].buf = addr;

	msg[1].addr = i2c->addr;
	msg[1].flags = 1;
	msg[1].len = data_len;
	msg[1].buf = data;

	return i2c_transfer(i2c->adapter, msg, 2);
}

uint32_t aw933xx_sar_pow2(uint32_t cnt)
{
	uint32_t i = 0;
	uint32_t sum = 1;

	if (cnt == 0) {
		sum = 1;
	} else {
		for (i = 0; i < cnt; i++)
			sum *= 2;
	}

	return sum;
}

static void aw933xx_disable_irq(struct aw933xx_cap *p_cap)
{
	if (p_cap->irq_init.host_irq_stat == IRQ_ENABLE) {
		disable_irq(p_cap->irq_init.to_irq);
		p_cap->irq_init.host_irq_stat = IRQ_DISABLE;
	}
}

static void aw933xx_enable_irq(struct aw933xx_cap *p_cap)
{
	if (p_cap->irq_init.host_irq_stat == IRQ_DISABLE) {
		enable_irq(p_cap->irq_init.to_irq);
		p_cap->irq_init.host_irq_stat = IRQ_ENABLE;
	}
}

static int32_t aw933xx_i2c_read(struct i2c_client *i2c, uint16_t reg_addr16, uint32_t *reg_data32)
{
	int8_t cnt = AW933XX_I2C_RETRIES;
	int32_t ret = -1;
	uint8_t r_buf[6] = {0};

	if (i2c == NULL)
		return -AW_ERR;

	r_buf[0] = (unsigned char)(reg_addr16 >> OFFSET_BIT_8);
	r_buf[1] = (unsigned char)(reg_addr16);

	do {
		ret = awinic_i2c_read(i2c, r_buf, 2, &r_buf[2], 4);
		if (ret < 0)
			AWLOGE(&i2c->dev, "i2c read error reg: 0x%04x, ret= %d cnt= %d", reg_addr16, ret, cnt);
		else
			break;
		usleep_range(2000, 3000);
	} while (cnt--);

	if (cnt < 0) {
		AWLOGE(&i2c->dev, "i2c read error!");
		return -AW_ERR;
	}

	*reg_data32 = ((uint32_t)r_buf[5] << OFFSET_BIT_0) | ((uint32_t)r_buf[4] << OFFSET_BIT_8) |
				  ((uint32_t)r_buf[3] << OFFSET_BIT_16) | ((uint32_t)r_buf[2] << OFFSET_BIT_24);

	return AW_OK;
}

static int32_t aw933xx_i2c_write(struct i2c_client *i2c, uint16_t reg_addr16, uint32_t reg_data32)
{
	int8_t cnt = AW933XX_I2C_RETRIES;
	int32_t ret = -1;
	uint8_t w_buf[6] = {0};

	if (i2c == NULL)
		return -AW_ERR;

	/*reg_addr*/
	w_buf[0] = (uint8_t)(reg_addr16 >> OFFSET_BIT_8);
	w_buf[1] = (uint8_t)(reg_addr16);
	/*data*/
	w_buf[2] = (uint8_t)(reg_data32 >> OFFSET_BIT_24);
	w_buf[3] = (uint8_t)(reg_data32 >> OFFSET_BIT_16);
	w_buf[4] = (uint8_t)(reg_data32 >> OFFSET_BIT_8);
	w_buf[5] = (uint8_t)(reg_data32);

	do {
		ret = awinic_i2c_write(i2c, w_buf, ARRAY_SIZE(w_buf));
		if (ret < 0) {
			AWLOGE(&i2c->dev, "i2c write error reg: 0x%04x data: 0x%08x, ret= %d cnt= %d",
				   reg_addr16, reg_data32, ret, cnt);
		} else {
			break;
		}
	} while (cnt--);

	if (cnt < 0) {
		AWLOGE(&i2c->dev, "i2c write error!");
		return -AW_ERR;
	}

	return AW_OK;
}

static int32_t aw933xx_flash_write(struct aw933xx_cap *p_cap, struct aw933xx_flash_data *data)
{
	struct file *filp;
#if LINUX_VERSION_CODE < KERNEL_VERSION(5,19,0)
	mm_segment_t old_fs;
#endif
	loff_t pos = 0;
	int ret;

	filp = filp_open(WEAR_OPEN_FILE, O_WRONLY | O_CREAT | O_SYNC, 0640);
	if (IS_ERR(filp)) {
		AWLOGE(p_cap->dev, "Failed to open file: %ld\n", PTR_ERR(filp));
		return PTR_ERR(filp);
	}

#if LINUX_VERSION_CODE < KERNEL_VERSION(5,19,0)
	old_fs = get_fs();
	set_fs(KERNEL_DS);
#endif

	//write data
	ret = kernel_write(filp, data, sizeof(*data), &pos);
	if (ret != sizeof(*data)) {
		AWLOGE(p_cap->dev, "Failed to write file: %d\n", ret);
		ret = -EIO;
	} else {
		vfs_fsync(filp, 1);
		ret = 0;
	}

#if LINUX_VERSION_CODE < KERNEL_VERSION(5,19,0)
	set_fs(old_fs);
#endif
	filp_close(filp, NULL);

	return ret;
}

static int32_t aw933xx_flash_read(struct aw933xx_cap *p_cap, struct aw933xx_flash_data *data)
{

	struct file *filp;
#if LINUX_VERSION_CODE < KERNEL_VERSION(5,19,0)
	mm_segment_t old_fs;
#endif
	loff_t pos = 0;
	int ret;

	filp = filp_open(WEAR_OPEN_FILE, O_RDONLY, 0);
	if (IS_ERR(filp)) {
		AWLOGE(p_cap->dev, "Failed to open file: %ld\n", PTR_ERR(filp));
		return PTR_ERR(filp);
	}
#if LINUX_VERSION_CODE < KERNEL_VERSION(5,19,0)
	old_fs = get_fs();
	set_fs(KERNEL_DS);
#endif

	ret = kernel_read(filp, data, sizeof(*data), &pos);
	if (ret != sizeof(*data)) {
		AWLOGE(p_cap->dev, "Failed to read file: %d\n", ret);
		ret = -EIO;
	} else {
		ret = 0;
	}

#if LINUX_VERSION_CODE < KERNEL_VERSION(5,19,0)
	set_fs(old_fs);
#endif
	filp_close(filp, NULL);

	return ret;
}


static int32_t aw933xx_i2c_write_bits(struct i2c_client *i2c, uint16_t reg_addr16, uint32_t mask, uint32_t val)
{
	uint32_t reg_val;

	aw933xx_i2c_read(i2c, reg_addr16, &reg_val);
	reg_val &= mask;
	reg_val |= (val & (~mask));
	aw933xx_i2c_write(i2c, reg_addr16, reg_val);

	return AW_OK;
}

static int32_t aw933xx_i2c_read_seq(struct i2c_client *i2c, uint8_t *addr,
		uint8_t addr_len, uint8_t *data, uint16_t data_len)
{
	int8_t cnt = AW933XX_I2C_RETRIES;
	int32_t ret = -AW_ERR;

	do {
		ret = awinic_i2c_read(i2c, addr, addr_len, data, data_len);
		if (ret < 0)
			AWLOGE(&i2c->dev, "aw933xx cap i2c write error %d", ret);
		else
			break;
		usleep_range(AW933XX_RW_RETRY_TIME_MIN, AW933XX_RW_RETRY_TIME_MAX);
	} while (cnt--);

	if (cnt < 0) {
		AWLOGE(&i2c->dev, "aw933xx cap i2c read error!");
		return -AW_ERR;
	}

	return AW_OK;
}

static int32_t aw933xx_i2c_write_seq(struct i2c_client *i2c, uint8_t *tr_data, uint16_t len)
{
	int8_t cnt = AW933XX_I2C_RETRIES;
	int32_t ret = -AW_ERR;

	do {
		ret = awinic_i2c_write(i2c, tr_data, len);
		if (ret < 0)
			AWLOGE(&i2c->dev, "aw933xx cap write seq error %d", ret);
		else
			break;
		usleep_range(AW933XX_RW_RETRY_TIME_MIN, AW933XX_RW_RETRY_TIME_MAX);
	} while (cnt--);

	if (cnt < 0) {
		AWLOGE(&i2c->dev, "aw933xx cap write error!");
		return -AW_ERR;
	}

	return AW_OK;
}

static int32_t aw933xx_regulator_is_get_voltage(struct aw933xx_cap *p_cap)
{
	uint32_t cnt = 10;
	int32_t voltage_val = 0;

	AWLOGE(p_cap->dev, "enter");

	while (cnt--) {
		voltage_val = regulator_get_voltage(p_cap->vcc);
		AWLOGE(p_cap->dev, "aw933xx voltage is : %d uv", voltage_val);
		if (voltage_val >= AW933XX_VCC_MIN_UV)
			return AW_OK;
		mdelay(1);
	}
	// Ensure that the chip initialization is completed
	msleep(20);

	return -AW_VERS_ERR;
}

static void aw933xx_set_cs_as_irq(struct aw933xx_cap *p_cap, int flag)
{
	if (flag == AW933XX_CS2_IRQ) {
		aw933xx_i2c_write(p_cap->i2c, 0xfff4, 0x3c00d013);
		aw933xx_i2c_write(p_cap->i2c, 0xc100, 0x00000020);
		aw933xx_i2c_write(p_cap->i2c, 0xe018, 0x00000004);
	} else if (flag == AW933XX_CS5_IRQ) {
		aw933xx_i2c_write(p_cap->i2c, 0xfff4, 0x3c00d013);
		aw933xx_i2c_write(p_cap->i2c, 0xc100, 0x00000800);
		aw933xx_i2c_write(p_cap->i2c, 0xe018, 0x00000020);
	} else {
		aw933xx_i2c_write(p_cap->i2c, 0xfff4, 0x3c00d013);
		aw933xx_i2c_write(p_cap->i2c, 0xc100, 0x00000000);
		aw933xx_i2c_write(p_cap->i2c, 0xe018, 0x00000000);
	}
}

static void aw933xx_mode_set(struct aw933xx_cap *p_cap, enum aw933xx_op_mode mode)
{
	uint32_t reg_data = 0;

	if (mode == AW933XX_ACTIVE_MODE) {
		if (p_cap->last_mode == AW933XX_DEEPSLEEP_MODE) {
			aw933xx_i2c_write_bits(p_cap->i2c, REG_CHIPSTAT,
					~AW933XX_CPU_OSC_CTRL_MASK, AW933XX_CPU_OSC_CTRL_MASK);
		}

		aw933xx_i2c_write(p_cap->i2c, REG_CMD, AW933XX_ACTIVE_MODE);
	} else if (mode == AW933XX_SLEEP_MODE) {
		if (p_cap->last_mode == AW933XX_DEEPSLEEP_MODE) {
			aw933xx_i2c_write_bits(p_cap->i2c, REG_CHIPSTAT,
					~AW933XX_CPU_OSC_CTRL_MASK, AW933XX_CPU_OSC_CTRL_MASK);
		}
		aw933xx_i2c_write(p_cap->i2c, REG_CMD, AW933XX_SLEEP_MODE);

	} else if (mode == AW933XX_DEEPSLEEP_MODE) {
		aw933xx_i2c_write(p_cap->i2c, REG_CMD, AW933XX_DEEPSLEEP_MODE);
	}
	p_cap->last_mode = mode;
	aw933xx_i2c_read(p_cap->i2c, 0x001c, &reg_data);
}

// update code ram and reg start
static int32_t aw933xx_update_code_ram_param(struct aw933xx_cap *p_cap)
{
	if (p_cap->code_ram_info->bin_name == NULL)
		return -AW_ERR;

	return AW_OK;
}

static int32_t aw933xx_update_reg_param(struct aw933xx_cap *p_cap)
{
	if (p_cap->reg_bin_info == NULL || p_cap->reg_bin_info->bin_name == NULL)
		return -AW_ERR;

	return AW_OK;
}

static void aw933xx_convert_little_endian_2_big_endian(struct aw_bin *aw_bin)
{
	int i = 0;
	uint32_t start_index = aw_bin->header_info[0].valid_data_addr;
	uint32_t fw_len = aw_bin->header_info[0].fw_size_1 + aw_bin->header_info[0].fw_size_2;
	uint32_t uints = fw_len / AW933XX_SRAM_UPDATE_ONE_UINT_SIZE;
	uint8_t tmp1 = 0;
	uint8_t tmp2 = 0;
	uint8_t tmp3 = 0;
	uint8_t tmp4 = 0;

	for (i = 0; i < uints; i++) {
		tmp1 = aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE + 3];
		tmp2 = aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE + 2];
		tmp3 = aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE + 1];
		tmp4 = aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE];
		aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE] = tmp1;
		aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE + 1] = tmp2;
		aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE + 2] = tmp3;
		aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_UINT_SIZE + 3] = tmp4;
	}
}

static int32_t aw933xx_coderam_write_check(struct aw933xx_cap *p_cap,
		uint16_t addr, uint8_t *dat, uint32_t len, uint8_t ram_flag)
{
	uint8_t ret = 0;
	uint8_t *r_buf = NULL;
	uint8_t addr_buf[2] = {0};
	uint16_t i = 0;
	// AWLOGE(p_cap->dev, "addr=0x%08X, len = %d", addr, len);
	if (len > AW933XX_SRAM_UPDATE_ONE_PACK_SIZE + 2) {
		AWLOGE(p_cap->dev, "coderam write len error, max = %d, read = %d",
				AW933XX_SRAM_UPDATE_ONE_PACK_SIZE, len);
		return -AW_ERR;
	}
	if (ram_flag == AW933XX_RAM_UPDATE) {

		ret = aw933xx_i2c_write_seq(p_cap->i2c, dat, len);
		if (ret != AW_OK) {
			AWLOGE(p_cap->dev, " 0x%x, write_seq error(%d)!", addr, ret);
			return ret;
		}
	}

	r_buf = kzalloc(AW933XX_SRAM_UPDATE_ONE_PACK_SIZE, GFP_KERNEL);
	if (r_buf == NULL) {
		AWLOGE(p_cap->dev, "%s malloc error", __func__);
		return -AW_ERR;
	}

	addr_buf[0] = (uint8_t)(addr >> OFFSET_BIT_8);
	addr_buf[1] = (uint8_t)addr;
	ret = aw933xx_i2c_read_seq(p_cap->i2c, addr_buf, 2, r_buf, len - 2);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "0x%x, read_seq error!", addr);
		goto err_out;
	}

	if (memcmp(dat + 2, r_buf, len - 2) != 0) {
		AWLOGE(p_cap->dev, "read is not equal to write 0x%x\n", addr);

		for (i = 0; i < len-2; i++)
			AWLOGE(p_cap->dev, "r_buf 0x%x,dat 0x%x\n", r_buf[i], dat[i+2]);

		ret = -AW_ERR;
	}

err_out:
	kfree(r_buf);

	return ret;
}
/**
 * @brief  |----------------code ram-----------------|
 *         |--- app filled here---|--fill with 0xff--|
 *       0x2000                                    0x4fff
 *
 *         if the size of app is less than the size of coderam, the rest of
 *         ram is filled with 0xff.
 * @param offset the rear addr of app
 * @return int32_t
 */
static int32_t aw933xx_sram_fill_not_wrote_area(struct aw933xx_cap *p_cap,
		uint32_t offset, uint8_t ram_flag)
{
	uint8_t *buf = NULL;
	int32_t ret = 0;
	uint32_t i = 0;
	uint32_t write_len = 0;
	uint32_t download_addr_with_ofst = 0;
	uint32_t last_pack_len = (AW933XX_SRAM_END_ADDR - offset) %
		AW933XX_SRAM_UPDATE_ONE_PACK_SIZE;
	uint32_t pack_cnt = last_pack_len == 0 ?
		((AW933XX_SRAM_END_ADDR - offset) / AW933XX_SRAM_UPDATE_ONE_PACK_SIZE) :
		((AW933XX_SRAM_END_ADDR - offset) / AW933XX_SRAM_UPDATE_ONE_PACK_SIZE) + 1;

	AWLOGE(p_cap->dev, "last_pack_len = %d", last_pack_len);
	AWLOGE(p_cap->dev, "pack_cnt = %d", pack_cnt);
	AWLOGE(p_cap->dev, "offset = 0x%x", offset);

	buf = kzalloc(AW933XX_SRAM_UPDATE_ONE_PACK_SIZE + 2, GFP_KERNEL);
	if (buf == NULL) {
		AWLOGE(p_cap->dev, "%s malloc error", __func__);
		return -AW_ERR;
	}
	memset(buf, 0xff, AW933XX_SRAM_UPDATE_ONE_PACK_SIZE + 2);

	for (i = 0; i < pack_cnt; i++) {
		download_addr_with_ofst = offset + i * AW933XX_SRAM_UPDATE_ONE_PACK_SIZE;
		*(buf + 0) = (uint8_t)(download_addr_with_ofst >> OFFSET_BIT_8);
		*(buf + 1) = (uint8_t)(download_addr_with_ofst);
		write_len = (i == (pack_cnt - 1) && last_pack_len) ?
			last_pack_len : AW933XX_SRAM_UPDATE_ONE_PACK_SIZE;
		ret = aw933xx_coderam_write_check(p_cap, download_addr_with_ofst, buf,
				write_len + 2, ram_flag);
		if (ret != AW_OK)
			break;
	}

	kfree(buf);

	return ret;
}

static int32_t aw933xx_sram_data_write(struct aw_bin *aw_bin, struct aw933xx_cap *p_cap, uint8_t ram_flag, uint32_t start_addr, uint32_t end_addr, uint32_t fw_len)
{
	uint8_t *buf = NULL;
	int32_t ret = 0;
	uint32_t i = 0;
	uint32_t write_len = 0;
	uint32_t pack_cnt = 0;
	uint32_t fw_bin_version = aw_bin->header_info[0].app_version;
	uint32_t download_addr = start_addr;
	uint32_t last_pack_len = fw_len % AW933XX_SRAM_UPDATE_ONE_PACK_SIZE;
	uint32_t download_addr_with_ofst = 0;
	uint32_t start_index = 0;

	if (download_addr == AW933XX_SRAM_START_ADDR_1)
		start_index = aw_bin->header_info[0].valid_data_addr;
	else
		start_index = aw_bin->header_info[0].valid_data_addr + aw_bin->header_info[0].fw_size_1;

	pack_cnt = last_pack_len ? (fw_len / AW933XX_SRAM_UPDATE_ONE_PACK_SIZE) + 1 :
		(fw_len / AW933XX_SRAM_UPDATE_ONE_PACK_SIZE);

	AWLOGE(p_cap->dev, "fw_bin_version = 0x%x", fw_bin_version);
	AWLOGE(p_cap->dev, "download_addr = 0x%x", download_addr);
	AWLOGE(p_cap->dev, "start_index = %d", start_index);
	AWLOGE(p_cap->dev, " fw_len = %d,pack_cnt = %d", fw_len, pack_cnt);

	/* write data buf   |addr|data|  */
	buf = kzalloc(AW933XX_SRAM_UPDATE_ONE_PACK_SIZE + 2, GFP_KERNEL);
	if (buf == NULL) {
		AWLOGE(p_cap->dev, "aw933xx_coderam_data_write malloc error");
		return -AW_ERR;
	}

	for (i = 0; i < pack_cnt; i++) {
		memset(buf, 0, AW933XX_SRAM_UPDATE_ONE_PACK_SIZE + 2);
		download_addr_with_ofst = download_addr + i * AW933XX_SRAM_UPDATE_ONE_PACK_SIZE;
		write_len = (i == (pack_cnt - 1) && last_pack_len) ?
			last_pack_len : AW933XX_SRAM_UPDATE_ONE_PACK_SIZE;
		*(buf + 0) = (uint8_t)(download_addr_with_ofst >> OFFSET_BIT_8);
		*(buf + 1) = (uint8_t)(download_addr_with_ofst);
		memcpy(buf + 2, &aw_bin->info.data[start_index + i * AW933XX_SRAM_UPDATE_ONE_PACK_SIZE],
				write_len);

		ret = aw933xx_coderam_write_check(p_cap, download_addr_with_ofst, buf, write_len + 2, ram_flag);
		if (ret != AW_OK)
			goto err_out;
	}
	if (download_addr_with_ofst + write_len < end_addr && end_addr == AW933XX_SRAM_END_ADDR_1) {
		/* fill 0xff in the area that not worte. */
		ret = aw933xx_sram_fill_not_wrote_area(p_cap,
				download_addr_with_ofst + write_len, ram_flag);
		if (ret != AW_OK) {
			AWLOGE(p_cap->dev, "cnt%d, sram_fill_not_wrote_area error!\n", i);
			goto err_out;
		}
	}

err_out:
	kfree(buf);

	return ret;
}

static void aw933xx_cali_get_offset(struct aw933xx_cap *p_cap, uint32_t *offset_buf, int len, uint8_t aot_flag)
{
	uint32_t offset_f = 0, offset_c = 0, i = 0;
	uint32_t offset[AW933XX_CH_NUM_MAX];
	uint32_t reg_afe_cfg1[] = {REG_AFECFG1_CH0, REG_AFECFG1_CH1, REG_AFECFG1_CH2,
		REG_AFECFG1_CH3, REG_AFECFG1_CH4, REG_AFECFG1_CH5,
		REG_AFECFG1_CH6, REG_AFECFG1_CH7, REG_AFECFG1_CH8,
		REG_AFECFG1_CH9, REG_AFECFG1_CH10, REG_AFECFG1_CH11,};

	if (aot_flag == 1)
		msleep(AW933XX_AOT_DELAY_MS);

	//step 3: Read offset data and restore
	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		aw933xx_i2c_read(p_cap->i2c, reg_afe_cfg1[i], &offset[i]);
		AWLOGI(p_cap->dev, "aw933xx reg = 0x%x  data = 0x%x", reg_afe_cfg1[i], offset[i]);

		offset_c = (offset[i] >> AW_BIT8) & 0xff;
		offset_f = (offset[i] >> AW_BIT16) & 0xff;

		offset_c = offset_c * AW933XX_STEP_LEN_UNSIGNED_CAP_ROUGH_ADJ;
		offset_f = offset_f * AW933XX_STEP_LEN_UNSIGNED_CAP_FINE_ADJ;

		AWLOGI(p_cap->dev, "unsigned cap ofst ch%u: %u.%u pf\r\n",
					i,
					(offset_c +  offset_f) / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE,
					(offset_c +  offset_f) % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE);
		if (i < len && offset_buf != NULL)
			offset_buf[i] = offset[i];
	}
}

static int32_t aw933xx_read_init_over_irq(struct aw933xx_cap *cap)
{
	uint32_t cnt = 1000;
	uint32_t reg = 0;
	int32_t ret = 0;

	while (cnt--) {
		ret = aw933xx_i2c_read(cap->i2c, REG_IRQSRC, &reg);
		if (ret != 0) {
			AWLOGE(cap->dev, "i2c error %d", ret);
			return ret;
		}
		if ((reg & 0x01) == 0x01) {
			AWLOGE(cap->dev, "read init irq success!");
			aw933xx_i2c_read(cap->i2c, REG_FWVER, &reg);
			AWLOGE(cap->dev, "firmware version = 0x%08x", reg);
			return AW_OK;
		}
		usleep_range(10000, 10050);
	}
	AWLOGE(cap->dev, "read init over irq error");

	return -AW_ERR;
}

static int32_t aw933xx_update_code_ram(struct aw_bin *aw_bin, struct aw933xx_cap *p_cap, uint8_t ram_flag)
{
	struct i2c_client *i2c = p_cap->i2c;
	int32_t ret = 0;

	// step1: close coderam shutdown mode
	aw933xx_i2c_write(i2c, 0xfff4, 0x3c00d11f);

	if (ram_flag == AW933XX_RAM_UPDATE) {
		aw933xx_i2c_write(i2c, 0xc400, 0x21660000);
		// step 2: reset mcu only and set boot mode to 1. (0xf800 0x00010100)
		aw933xx_i2c_write(i2c, 0xF800, 0x0010100);
	}

	// step 3: enable data ram. (0xFFE4 0x3C000000)
	aw933xx_i2c_write(i2c, 0xFFE4, 0x3C000000);

	// setp 4: convert LD to BD
	aw933xx_convert_little_endian_2_big_endian(aw_bin);

	// step 5: write ram data.
	ret = aw933xx_sram_data_write(aw_bin, p_cap, ram_flag, AW933XX_SRAM_START_ADDR_1, AW933XX_SRAM_END_ADDR_1, aw_bin->header_info[0].fw_size_1);
	if (ret == AW_OK) {
		AWLOGI(p_cap->dev, "sram_data write or check sector1 OK");
	} else {
		AWLOGE(p_cap->dev, "sram_data write or check error");
		return -AW_ERR;
	}

	ret = aw933xx_sram_data_write(aw_bin, p_cap, ram_flag, AW933XX_SRAM_START_ADDR_2, AW933XX_SRAM_END_ADDR_2, aw_bin->header_info[0].fw_size_2);
	if (ret == AW_OK) {
		AWLOGI(p_cap->dev, "sram_data write or check sector2 OK");
	} else {
		AWLOGE(p_cap->dev, "sram_data write or check error");
		return -AW_ERR;
	}

	mdelay(100);

	if (ram_flag == AW933XX_RAM_UPDATE) {
		// step 6: exit reset mcu and boot cpu in ram. (0xf800 0x00010100)
		aw933xx_i2c_write(i2c, 0xf800, 0x00000100);
		// step 7: reset cpu (0xFF0C 0x0)
		aw933xx_i2c_write(i2c, 0xFF0C, 0x0);
	} else {
		// step3:close Decipher coderam
		aw933xx_i2c_write(i2c, 0xfff4, 0x3c00d103);
	}

	// step 8: Wait for chip initialization to complete
	msleep(500);
	if (ram_flag == AW933XX_RAM_UPDATE)
		return aw933xx_read_init_over_irq(p_cap);
	else
		return AW_OK;
}

static int32_t aw933xx_load_reg(struct aw_bin *aw_bin, struct i2c_client *i2c)
{
	uint32_t i = 0;
	int32_t ret = 0;
	uint16_t reg_addr = 0;
	uint32_t reg_data = 0;
	uint32_t start_addr = aw_bin->header_info[0].valid_data_addr;

	for (i = 0; i < aw_bin->header_info[0].valid_data_len; i += 6, start_addr += 6) {
		reg_addr = (aw_bin->info.data[start_addr]) |
				   aw_bin->info.data[start_addr + 1] << OFFSET_BIT_8;
		reg_data = aw_bin->info.data[start_addr + 2] |
				   (aw_bin->info.data[start_addr + 3] << OFFSET_BIT_8) |
				   (aw_bin->info.data[start_addr + 4] << OFFSET_BIT_16) |
				   (aw_bin->info.data[start_addr + 5] << OFFSET_BIT_24);

		ret = aw933xx_i2c_write(i2c, reg_addr, reg_data);
		if (ret < 0) {
			AWLOGE(&i2c->dev, "i2c write err");
			return -AW_ERR;
		}

		AWLOGE(&i2c->dev, "reg_addr = 0x%04x, reg_data = 0x%08x", reg_addr, reg_data);
	}

	return AW_OK;
}

static int32_t aw933xx_update_reg_by_bin(struct aw_bin *aw_bin, struct aw933xx_cap *p_cap)
{
	int32_t ret = 0;

	AWLOGE(p_cap->dev, "reg chip name: %s, soc chip name: %s, len = %d",
		   p_cap->chip_name, aw_bin->header_info[0].chip_type, aw_bin->info.len);

	ret = strncmp(p_cap->chip_name, aw_bin->header_info[0].chip_type,
			sizeof(aw_bin->header_info[0].chip_type));
	if (ret != 0) {
		AWLOGE(p_cap->dev, "load_binname(%s) incompatible with chip type(%s)",
			   p_cap->chip_name, aw_bin->header_info[0].chip_type);
	}

	p_cap->reg_bin_info->bin_data_ver = aw_bin->header_info[0].bin_data_ver;
	AWLOGE(p_cap->dev, "Bin_data_ver = 0x%x", p_cap->reg_bin_info->bin_data_ver);

	ret = aw933xx_load_reg(aw_bin, p_cap->i2c);

	return ret;
}

static int32_t aw933xx_parse_load_code_ram_bin(const struct firmware *cont,
		struct aw933xx_cap *p_cap, uint8_t ram_flag)
{
	struct aw_bin *aw_bin = NULL;
	int32_t ret = -AW_ERR;

	if (!cont) {
		AWLOGE(p_cap->dev, "def_reg_bin request error!");
		return -AW_ERR;
	}

	AWLOGE(p_cap->dev, "Bin file size: %d", (uint32_t)cont->size);

	aw_bin = kzalloc(cont->size + sizeof(struct aw_bin), GFP_KERNEL);
	if (!aw_bin) {
		kfree(aw_bin);
		release_firmware(cont);
		AWLOGE(p_cap->dev, "failed to allcating memory!");
		return -AW_ERR;
	}

	aw_bin->info.len = cont->size;
	memcpy(aw_bin->info.data, cont->data, cont->size);

	ret = aw_parsing_bin_file(aw_bin);
	if (ret < 0) {
		AWLOGE(p_cap->dev, "parse bin fail! ret = %d", ret);
		goto err;
	}

	ret = aw933xx_update_code_ram(aw_bin, p_cap, ram_flag);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "load code ram bin to chip failed!");
		goto err;
	}
	// when coderam load end, the chip will go sleep mode
	p_cap->last_mode = AW933XX_SLEEP_MODE;
	AWLOGE(p_cap->dev, "load code ram bin ok!!!");
	p_cap->code_ram_info->bin_data_ver = aw_bin->header_info[0].bin_data_ver;
	return AW_OK;
err:
	if (aw_bin != NULL)
		kfree(aw_bin);

	return -AW_ERR;
}

static int32_t aw933xx_parse_load_reg_bin(const struct firmware *cont, struct aw933xx_cap *p_cap)
{
	struct aw_bin *aw_bin = NULL;
	int32_t ret = -AW_ERR;

	if (!cont) {
		AWLOGE(p_cap->dev, "def_reg_bin request error!");
		return -AW_ERR;
	}

	AWLOGE(p_cap->dev, "Bin file size: %d", (uint32_t)cont->size);

	aw_bin = kzalloc(cont->size + sizeof(struct aw_bin), GFP_KERNEL);
	if (!aw_bin) {
		kfree(aw_bin);
		release_firmware(cont);
		AWLOGE(p_cap->dev, "failed to allcating memory!");
		return -AW_ERR;
	}

	aw_bin->info.len = cont->size;
	memcpy(aw_bin->info.data, cont->data, cont->size);

	ret = aw_parsing_bin_file(aw_bin);
	if (ret < 0) {
		AWLOGE(p_cap->dev, "parse bin fail! ret = %d", ret);
		goto err;
	}

	ret = aw933xx_update_reg_by_bin(aw_bin, p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "load reg bin to chip failed!");
		goto err;
	}

	AWLOGE(p_cap->dev, "load reg bin ok!!!");

	return AW_OK;
err:
	if (aw_bin != NULL)
		kfree(aw_bin);

	return -AW_ERR;
}

static int32_t aw933xx_load_code_ram_bin(struct aw933xx_cap *p_cap, uint8_t ram_flag)
{
	int32_t ret = -AW_ERR;
	const struct firmware *fw = NULL;

	AWLOGE(p_cap->dev, "name :%s", p_cap->code_ram_info->bin_name);

	ret = request_firmware(&fw, p_cap->code_ram_info->bin_name, p_cap->dev);
	AWLOGE(p_cap->dev, "request_firmware ret = %d", ret);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "parse %s error!", p_cap->code_ram_info->bin_name);
		return -AW_ERR;
	}

	ret = aw933xx_parse_load_code_ram_bin(fw, p_cap, ram_flag);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "reg_bin %s load error!", p_cap->code_ram_info->bin_name);
		p_cap->code_ram_bin_load_flag = false;
		return -AW_ERR;
	}
	p_cap->code_ram_bin_load_flag = true;
	return AW_OK;
}

static int32_t aw933xx_load_reg_bin(struct aw933xx_cap *p_cap)
{
	int32_t ret = -AW_ERR;
	const struct firmware *fw = NULL;

	AWLOGE(p_cap->dev, "name :%s", p_cap->reg_bin_info->bin_name);

	ret = request_firmware(&fw, p_cap->reg_bin_info->bin_name, p_cap->dev);
	AWLOGE(p_cap->dev, "request_firmware ret = %d", ret);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "parse %s error!", p_cap->reg_bin_info->bin_name);
		return -AW_ERR;
	}

	ret = aw933xx_parse_load_reg_bin(fw, p_cap);
	if (ret != AW_OK) {
		p_cap->reg_bin_load_flag = -AW_ERR;
		AWLOGE(p_cap->dev, "reg_bin %s load error!", p_cap->reg_bin_info->bin_name);
		return -AW_ERR;
	}
	p_cap->reg_bin_load_flag = AW_OK;
	return AW_OK;
}

static int32_t aw933xx_update_coderam_fw(struct aw933xx_cap *p_cap, uint8_t ram_flag)
{
	int32_t ret = -AW_ERR;

	AWLOGE(p_cap->dev, "enter");
	if (aw933xx_update_code_ram_param(p_cap) != AW_OK) {
		AWLOGE(p_cap->dev, "update_code_ram_param failed");
		return ret;
	}

	return aw933xx_load_code_ram_bin(p_cap, ram_flag);
}

static int32_t aw933xx_update_reg_fw(struct aw933xx_cap *p_cap)
{
	uint32_t ret = 0;

	ret = aw933xx_update_reg_param(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "update_reg_param failed");
		return ret;
	}

	return aw933xx_load_reg_bin(p_cap);
}

static int32_t aw933xx_para_loaded(struct i2c_client *i2c,
		const struct aw933xx_para_info *para_load)
{
	int32_t i = 0;
	int32_t ret = 0;

	for (i = 0; i < para_load->reg_arr_len; i = i + 2) {
		ret = aw933xx_i2c_write(i2c, (uint16_t)para_load->reg_arr[i],
				para_load->reg_arr[i + 1]);
		if (ret != AW_OK)
			return -AW_REG_LOAD_ERR;
		AWLOGE(&i2c->dev, "reg_addr = 0x%04x, reg_data = 0x%08x",
				para_load->reg_arr[i],
				para_load->reg_arr[i + 1]);
	}

	AWLOGE(&i2c->dev, "para writen completely");

	return AW_OK;
}

static int32_t aw933xx_wear_init(struct aw933xx_cap *p_cap)
{
	int32_t ret = 0;
	struct aw933xx_flash_data flash_data = p_cap->flash_data;

	AWLOGE(p_cap->dev, "enter");
	ret = aw933xx_flash_read(p_cap, &flash_data);
	if (ret) {
		AWLOGE(p_cap->dev, "flash read error %d", ret);
		return ret;
	}

	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_DET_WEAR0, flash_data.flash_wear0[0]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_REF_WEAR0, flash_data.flash_wear0[1]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_DET_WEAR0, flash_data.flash_wear0[2]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_REF_WEAR0, flash_data.flash_wear0[3]);

	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_DET_WEAR1, flash_data.flash_wear1[0]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_REF_WEAR1, flash_data.flash_wear1[1]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_DET_WEAR1, flash_data.flash_wear1[2]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_REF_WEAR1, flash_data.flash_wear1[3]);

	AWLOGI(p_cap->dev, "%08x, %08x, %08x, %08x, %08x, %08x, %08x, %08x,",
			flash_data.flash_wear0[0], flash_data.flash_wear0[1],
			flash_data.flash_wear0[2], flash_data.flash_wear0[3],
			flash_data.flash_wear1[0], flash_data.flash_wear1[1],
			flash_data.flash_wear1[2], flash_data.flash_wear1[3]);

	return ret;

}

static void aw933xx_check_no_wait(struct aw933xx_cap *p_cap)
{
	uint32_t ret = 0;

	aw933xx_disable_irq(p_cap);
	mutex_lock(&aw933xx_lock);

	ret = aw933xx_update_coderam_fw(p_cap, AW933XX_RAM_CHECK);
	if (ret != AW_OK)
		AWLOGE(p_cap->dev, "check ram firmware error!");
	else
		AWLOGE(p_cap->dev, "checkram firmware success!");

	aw933xx_enable_irq(p_cap);

	mutex_unlock(&aw933xx_lock);
}

static void aw933xx_get_offset_work(struct work_struct *work)
{
	struct aw933xx_cap *p_cap = container_of(work, struct aw933xx_cap, get_offset_work.work);

	aw933xx_cali_get_offset(p_cap, NULL, AW933XX_CH_NUM_MAX, 0);
}

static void aw933xx_get_offset_delay(struct aw933xx_cap *p_cap)
{
	AWLOGE(p_cap->dev, "enter");
	INIT_DELAYED_WORK(&p_cap->get_offset_work, aw933xx_get_offset_work);
	schedule_delayed_work(&p_cap->get_offset_work,
			msecs_to_jiffies(AW933XX_GET_OFFSET_DELAY_MS));
}

static void aw933xx_update_no_wait(struct aw933xx_cap *p_cap)
{
	uint32_t ret = 0;

	aw933xx_disable_irq(p_cap);
	mutex_lock(&aw933xx_lock);

	// 1. update code ram
	ret = aw933xx_update_coderam_fw(p_cap, AW933XX_RAM_UPDATE);
	if (ret != AW_OK)
		AWLOGE(p_cap->dev, "upgrade code ram firmware error!");
	else
		AWLOGE(p_cap->dev, "upgrade code ram firmware success!");

	// 2. update reg bin
	ret = aw933xx_update_reg_fw(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "upgrade reg firmware failed!, will use default set");
		aw933xx_para_loaded(p_cap->i2c, p_cap->para_info);
	}

	if (p_cap->dts_info.wear_open_enable)
		aw933xx_wear_init(p_cap);

	if (p_cap->chip_id == AW93307_CHIP_ID)
		aw933xx_set_cs_as_irq(p_cap, AW933XX_CSX_TO_IRQ);
	// 3. active chip
	aw933xx_mode_set(p_cap, p_cap->chip_mode_info->init_mode);

	if (p_cap->irq_init.host_irq_stat == IRQ_DISABLE) {
		enable_irq(p_cap->irq_init.to_irq);
		p_cap->irq_init.host_irq_stat = IRQ_ENABLE;
	}


	aw933xx_get_offset_delay(p_cap);

	p_cap->driver_code_init_over_flag = true;

	mutex_unlock(&aw933xx_lock);
}

static void aw933xx_update_work(struct work_struct *work)
{
	struct aw933xx_cap *p_cap = container_of(work, struct aw933xx_cap, update_work.work);

	aw933xx_update_no_wait(p_cap);
}

static void aw933xx_update_delay(struct aw933xx_cap *p_cap)
{
	AWLOGE(p_cap->dev, "enter");
	INIT_DELAYED_WORK(&p_cap->update_work, aw933xx_update_work);
	schedule_delayed_work(&p_cap->update_work,
			msecs_to_jiffies(AW933XX_POWER_ON_SYSFS_DELAY_MS));
}

// update code ram end

static int32_t aw933xx_regulator_power_init(struct aw933xx_cap *p_cap)
{
	int32_t rc = 0;
	uint8_t vcc_name[20] = {0};

	AWLOGE(p_cap->dev, "aw933xx power init enter");

	snprintf(vcc_name, sizeof(vcc_name), "vcc%u", p_cap->dts_info.cap_num);
	AWLOGE(p_cap->dev, "vcc_name = %s", vcc_name);

	p_cap->vcc = regulator_get(p_cap->dev, vcc_name);
	if (IS_ERR(p_cap->vcc)) {
		rc = PTR_ERR(p_cap->vcc);
		AWLOGE(p_cap->dev, "regulator get failed vcc rc = %d", rc);
		return -AW_ERR;
	}

	if (regulator_count_voltages(p_cap->vcc) > 0) {
		rc = regulator_set_voltage(p_cap->vcc, AW933XX_VCC_MIN_UV, AW933XX_VCC_MAX_UV);
		if (rc) {
			AWLOGE(p_cap->dev, "regulator set vol failed rc = %d", rc);
			goto reg_vcc_put;
		}
	}

	return AW_OK;

reg_vcc_put:
	regulator_put(p_cap->vcc);

	return -AW_ERR;
}

static void aw933xx_power_enable(struct aw933xx_cap *p_cap, bool on)
{
	int32_t rc = 0;

	AWLOGE(p_cap->dev, "aw933xx power enable enter");

	if (on) {
		rc = regulator_enable(p_cap->vcc);
		if (rc) {
			AWLOGE(p_cap->dev, "regulator_enable vol failed rc = %d", rc);
		} else {
			p_cap->power_enable = true;
			msleep(20);
		}
	} else {
		rc = regulator_disable(p_cap->vcc);
		if (rc)
			AWLOGE(p_cap->dev, "regulator_disable vol failed rc = %d", rc);
		else
			p_cap->power_enable = false;
	}
}

static void aw933xx_power_deinit(struct aw933xx_cap *p_cap)
{
	if (p_cap->power_enable) {
		// Turn off the power output. However,
		// it may not be turned off immediately
		// There are scenes where power sharing can exist
		regulator_disable(p_cap->vcc);
		regulator_put(p_cap->vcc);
	}
}

static int32_t aw933xx_regulator_power(struct aw933xx_cap *p_cap)
{
	struct aw933xx_dts_info *p_dts_info = &p_cap->dts_info;
	int32_t ret = 0;

	p_dts_info->use_regulator_flag =
		of_property_read_bool(p_cap->i2c->dev.of_node, "aw_cap,regulator-power-supply");
	AWLOGE(p_cap->dev, "regulator-power-supply = <%d>", p_dts_info->use_regulator_flag);

	// Configure the use of regulator power supply in DTS
	if (p_cap->dts_info.use_regulator_flag == true) {
		ret = aw933xx_regulator_power_init(p_cap);
		if (ret != AW_OK) {
			AWLOGE(p_cap->dev, "power init failed");
			return ret;
		}
		aw933xx_power_enable(p_cap, AW_TRUE);
		ret = aw933xx_regulator_is_get_voltage(p_cap);
		if (ret != AW_OK) {
			AWLOGE(p_cap->dev, "get_voltage failed");
			aw933xx_power_deinit(p_cap);
		}
	}

	return ret;
}

static int32_t aw933xx_pinctrl_init(struct aw933xx_cap *p_cap)
{
	struct aw933xx_pinctrl *pinctrl = &p_cap->pinctrl;
	uint8_t pin_default_name[50] = {0};
	uint8_t pin_output_low_name[50] = {0};
	uint8_t pin_output_high_name[50] = {0};

	AWLOGE(p_cap->dev, "enter");

	pinctrl->pinctrl = devm_pinctrl_get(p_cap->dev);
	if (IS_ERR_OR_NULL(pinctrl->pinctrl)) {
		AWLOGE(p_cap->dev, "%s:No pinctrl found\n", __func__);
		pinctrl->pinctrl = NULL;
		return -EINVAL;
	}

	snprintf(pin_default_name, sizeof(pin_default_name),
			"aw933xx_%u", p_cap->dts_info.cap_num);
	AWLOGE(p_cap->dev, "pin_default_name = %s", pin_default_name);
	pinctrl->default_sta = pinctrl_lookup_state(pinctrl->pinctrl, pin_default_name);
	if (IS_ERR_OR_NULL(pinctrl->default_sta)) {
		AWLOGE(p_cap->dev, "Failed get pinctrl state:default state");
		goto exit_pinctrl_init;
	}

	snprintf(pin_output_high_name, sizeof(pin_output_high_name),
			"aw_int_output_high_sar%u", p_cap->dts_info.cap_num);
	AWLOGE(p_cap->dev, "pin_output_high_name = %s", pin_output_high_name);
	pinctrl->int_out_high = pinctrl_lookup_state(pinctrl->pinctrl, pin_output_high_name);
	if (IS_ERR_OR_NULL(pinctrl->int_out_high)) {
		AWLOGE(p_cap->dev, "Failed get pinctrl state:output_high");
		goto exit_pinctrl_init;
	}

	snprintf(pin_output_low_name, sizeof(pin_output_low_name),
			"aw_int_output_low_sar%u", p_cap->dts_info.cap_num);
	AWLOGE(p_cap->dev, "pin_output_low_name = %s", pin_output_low_name);
	pinctrl->int_out_low = pinctrl_lookup_state(pinctrl->pinctrl, pin_output_low_name);
	if (IS_ERR_OR_NULL(pinctrl->int_out_low)) {
		AWLOGE(p_cap->dev, "Failed get pinctrl state:output_low");
		goto exit_pinctrl_init;
	}

	AWLOGE(p_cap->dev, "Success init pinctrl");

	return 0;

exit_pinctrl_init:
	devm_pinctrl_put(pinctrl->pinctrl);
	pinctrl->pinctrl = NULL;

	return -EINVAL;
}

static void aw933xx_pinctrl_deinit(struct aw933xx_cap *p_cap)
{
	if (p_cap->pinctrl.pinctrl)
		devm_pinctrl_put(p_cap->pinctrl.pinctrl);
}

static int32_t aw933xx_parse_dts(struct device *dev, struct device_node *np,
		struct aw933xx_dts_info *p_dts_info)
{
	int32_t val = 0;

	// get cap num
	val = of_property_read_u32(np, "cap-num", &p_dts_info->cap_num);
	AWLOGI(dev, "cap num = %d", p_dts_info->cap_num);
	if (val != 0) {
		AWLOGE(dev, "multiple cap failed!");
		return -AW_ERR;
	}

	// get irq gpio
	p_dts_info->irq_gpio = of_get_named_gpio(np, "irq-gpio", 0);
	if (p_dts_info->irq_gpio < 0) {
		p_dts_info->irq_gpio = -1;
		AWLOGE(dev, "no irq gpio provided.");
		return -AW_ERR;
	}
	AWLOGI(dev, "irq gpio provided ok.");

	// get channel use flag
	val = of_property_read_u32(np, "channel_use_flag", &p_dts_info->channel_use_flag);
	AWLOGI(dev, "channel_use_flag = 0x%x", p_dts_info->channel_use_flag);
	if (val != 0) {
		AWLOGE(dev, "channel_use_flag failed!");
		return -AW_ERR;
	}

	// get pin_set_inter_pull-up
	p_dts_info->use_inter_pull_up = of_property_read_bool(np, "aw_cap,pin_set_inter_pull-up");
	AWLOGI(dev, "aw_cap,use_inter_pull_up = <%d>", p_dts_info->use_inter_pull_up);

	// get  using pm ops
	p_dts_info->use_pm = of_property_read_bool(np, "aw_cap,using_pm_ops");
	AWLOGI(dev, "aw_cap, using_pm_ops = <%d>", p_dts_info->use_pm);

	// get  wear_open_enable
	p_dts_info->wear_open_enable = of_property_read_bool(np, "aw_cap,wear_open_enable");
	AWLOGI(dev, "aw_cap, using_pm_ops = <%d>", p_dts_info->use_pm);

	return AW_OK;
}

static int32_t aw933xx_check_chipid(struct aw933xx_cap *p_cap)
{
	uint32_t reg_val = 0;
	int32_t ret = -AW_ERR;

	ret = aw933xx_i2c_read(p_cap->i2c, REG_CHIP_ID0, &reg_val);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read chip id failed, ret = %d", ret);
		return ret;
	}
	p_cap->chip_id = reg_val;
	switch (reg_val) {
	case AW93303_CHIP_ID:
		memcpy(p_cap->chip_name, AW93303_NAME, 8);
		AWLOGE(p_cap->dev, "AW93303 detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AW93303BFOR_CHIP_ID:
		memcpy(p_cap->chip_name, AW93303_NAME, 8);
		AWLOGE(p_cap->dev, "AW93303BFOR detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AW93305_CHIP_ID:
		memcpy(p_cap->chip_name, AW93305_NAME, 8);
		AWLOGE(p_cap->dev, "AW93305 detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AW93305BFOR_CHIP_ID:
		memcpy(p_cap->chip_name, AW93305_NAME, 8);
		AWLOGE(p_cap->dev, "AW93305BFOR detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AW93307_CHIP_ID:
		memcpy(p_cap->chip_name, AW93307_NAME, 8);
		AWLOGE(p_cap->dev, "AW93307 detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AW93310_CHIP_ID:
		memcpy(p_cap->chip_name, AW93310_NAME, 8);
		AWLOGE(p_cap->dev, "AW93310 detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AW93312_CHIP_ID:
		memcpy(p_cap->chip_name, AW93312_NAME, 8);
		AWLOGE(p_cap->dev, "AW93312 detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	case AWS93312PLR_CHIP_ID:
		memcpy(p_cap->chip_name, AWS93312PLR_NAME, 9);
		AWLOGE(p_cap->dev, "AWS93312PLR detected 0x%08x", reg_val);
		ret = AW_OK;
		break;
	default:
		ret = AW_ERR;
		AWLOGE(p_cap->dev, "chip error 0x%08x", reg_val);
		break;
	}

	return ret;
}

static void aw933xx_init_other_val(struct aw933xx_cap *p_cap)
{
	mutex_init(&aw933xx_lock);
	p_cap->pm_info = &g_aw933xx_pm_info;
	p_cap->p_reg_list = &g_aw933xx_reg_list;
	p_cap->chip_mode_info = &g_aw933xx_chip_mode_info;
	p_cap->code_ram_info = &g_aw933xx_code_ram_info;
	p_cap->p_diff = &g_aw933xx_diff_info;
	p_cap->para_info = &g_aw933xx_para_info;
	p_cap->reg_bin_info = &g_aw933xx_reg_bin_info;
	p_cap->irq_cfg = &g_aw933xx_irq_cfg;
	p_cap->driver_code_init_over_flag = false;
	p_cap->code_ram_bin_load_flag = false;
	p_cap->fault_flag = AW933XX_HEALTHY;
};

/******************* cap test start *************************/


static ssize_t offset_cali_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	uint32_t offset[AW933XX_CH_NUM_MAX];
	ssize_t len = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	int i;
	uint32_t  offset_f = 0, offset_c = 0;

	aw933xx_cali_get_offset(p_cap, offset, AW933XX_CH_NUM_MAX, 1);

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {

		offset_c = (offset[i] >> AW_BIT8) & 0xff;
		offset_f = (offset[i] >> AW_BIT16) & 0xff;

		offset_c = offset_c * AW933XX_STEP_LEN_UNSIGNED_CAP_ROUGH_ADJ;
		offset_f = offset_f * AW933XX_STEP_LEN_UNSIGNED_CAP_FINE_ADJ;

		len += snprintf(buf + len, PAGE_SIZE - len,
				"offset[ch%d] = %u.%u pf(0x%x)\r\n",
				i,  (offset_c +  offset_f) / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE, (offset_c +  offset_f) % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE, offset[i]);
	}

	return len;
}

void aw933xx_short_circuit_detect_get_stat(struct aw933xx_cap *p_cap,
		uint32_t *p_gnd_stat, uint32_t *p_vcc_stat)
{
	uint32_t stat = 0, apb_store = 0, apb_val = 0;
	int i;

	aw933xx_i2c_write(p_cap->i2c, REG_CMD, AW933XX_SLEEP_MODE);

	aw933xx_i2c_read(p_cap->i2c, REG_ACCESS_APB_EN, &apb_store);
	apb_val = apb_store | 0x3C00D103;
	aw933xx_i2c_write(p_cap->i2c, REG_ACCESS_APB_EN, apb_val);

	aw933xx_i2c_write(p_cap->i2c, REG_MFP00, 0x555555);
	aw933xx_i2c_write(p_cap->i2c, REG_GPIODIR, 0);
	aw933xx_i2c_write(p_cap->i2c, REG_GPIOIBE, AW933XX_GPIO_DIRIN_EN);

	aw933xx_i2c_write(p_cap->i2c, REG_GPIOPU, AW933XX_GPIO_PU_EN);
	aw933xx_i2c_write(p_cap->i2c, REG_GPIOPD, AW933XX_GPIO_PD_DIS);
	aw933xx_i2c_read(p_cap->i2c, REG_GPIORDATA, &stat);
	*p_gnd_stat = stat;
	if (stat != 0x0fff) {
		for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
			if (((stat >> i) & 0x01) == 0) {
				AWLOGE(p_cap->dev, "aw933xx channel %d connect the ground.", i);
				return;
			}
		}
	}

	aw933xx_i2c_write(p_cap->i2c, REG_GPIOPU, AW933XX_GPIO_PU_DIS);
	aw933xx_i2c_write(p_cap->i2c, REG_GPIOPD, AW933XX_GPIO_PD_EN);
	aw933xx_i2c_read(p_cap->i2c, REG_GPIORDATA, &stat);
	*p_vcc_stat = stat;
	if (stat != 0) {
		for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
			if (((stat >> i) & 0x01) == 1) {
				AWLOGE(p_cap->dev, "aw933xx channel %d connect the power supply.", i);
				return;
			}
		}
	}

	// reset reg to pre-state.
	aw933xx_i2c_write(p_cap->i2c, REG_GPIOPU, 0x0);
	aw933xx_i2c_write(p_cap->i2c, REG_GPIOPD, 0x0);
	aw933xx_i2c_write(p_cap->i2c, REG_MFP00, 0x0);
	// aw933xx_i2c_write(p_cap->i2c, REG_IEB,  0x40);

	apb_val = apb_store | 0x3C000000;
	aw933xx_i2c_write(p_cap->i2c, REG_ACCESS_APB_EN, apb_val);
	aw933xx_i2c_write(p_cap->i2c, REG_CMD, AW933XX_ACTIVE_MODE);
}


static ssize_t short_circuit_detect_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	ssize_t len = 0;
	uint32_t gnd_stat = 0;
	uint32_t vcc_stat = 0;

	aw933xx_short_circuit_detect_get_stat(p_cap, &gnd_stat, &vcc_stat);
	len += snprintf(buf + len, PAGE_SIZE - len,
			"GND state = 0x%x, VCC_state = 0x%x\r\n",
			gnd_stat, vcc_stat);

	return len;
}

int aw933xx_read_diff(struct aw933xx_cap *p_cap, int32_t *diff)
{
	int ret, i;

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		ret = aw933xx_i2c_read(p_cap->i2c, REG_DIFF_CH0 + (i * AW_REG_STEP),
				(uint32_t *)diff + i);
		if (ret < 0) {
			AWLOGE(p_cap->dev, "read reg[0x%04X] diff failed: %d",
					REG_DIFF_CH0 + (i * AW_REG_STEP), ret);
			return ret;
		}
		AWLOGD(p_cap->dev, "diff: ch[%d]: %d", i, (int32_t) (*(diff + i) >> 10));
	}

	return 0;
}

int aw933xx_read_valid(struct aw933xx_cap *p_cap, int32_t *valid)
{
	int ret, i;

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		ret = aw933xx_i2c_read(p_cap->i2c, REG_VALID_CH0 + (i * AW_REG_STEP),
				(uint32_t *)valid + i);
		if (ret < 0) {
			AWLOGE(p_cap->dev, "read reg[0x%04X] valid failed: %d",
					REG_VALID_CH0 + (i * AW_REG_STEP), ret);
			return ret;
		}
		AWLOGD(p_cap->dev, "valid: ch[%d]: %d", i, (int32_t)(*(valid + i) >> 10));
	}

	return 0;
}

int aw933xx_read_raw(struct aw933xx_cap *p_cap, int32_t *raw)
{
	int ret, i;

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		ret = aw933xx_i2c_read(p_cap->i2c, REG_RAW_CH0 + (i * AW_REG_STEP),
				(uint32_t *)raw + i);
		if (ret < 0) {
			AWLOGE(p_cap->dev, "read reg[0x%04X] raw failed: %d",
					REG_RAW_CH0 + (i * AW_REG_STEP), ret);
			return ret;
		}
		AWLOGD(p_cap->dev, "raw: ch[%d]: %d", i, (int32_t)(*(raw + i) >> 10));
	}

	return 0;
}

int aw933xx_read_base(struct aw933xx_cap *p_cap, int32_t *base)
{
	int ret, i;

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		ret = aw933xx_i2c_read(p_cap->i2c, REG_BASELINE_CH0 + (i * AW_REG_STEP),
				(uint32_t *)base + i);
		if (ret < 0) {
			AWLOGE(p_cap->dev, "read reg[0x%04X] base failed: %d",
					REG_BASELINE_CH0 + (i * AW_REG_STEP), ret);
			return ret;
		}
		AWLOGD(p_cap->dev, "base: ch[%d]: %d", i, (int32_t)(*(base + i) >> 10));
	}

	return 0;
}

void aw933xx_diff_approach(struct aw933xx_cap *p_cap, int *diff_buf, int len)
{
	uint32_t sample_cnt = 100;
	int diff[AW933XX_CH_NUM_MAX];
	int diff_avg[AW933XX_CH_NUM_MAX];
	long long  diff_sum[AW933XX_CH_NUM_MAX];
	int i;

	memset(diff_avg, 0, sizeof(diff_avg));
	memset(diff_sum, 0, sizeof(diff_sum));
	memset(diff, 0, sizeof(diff));

	while (1) {
		sample_cnt--;
		if (sample_cnt <= 0) {
			sample_cnt = 100;
			break;
		}
		aw933xx_read_diff(p_cap, diff);
		for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
			diff[i] >>= 10;
			diff_sum[i] += diff[i];
		}
		usleep_range(10000, 10010);
	}

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		diff_avg[i] = diff_sum[i] / sample_cnt;
		AWLOGI(p_cap->dev, "aw933xx diff_avg[%d] = 0x%x", i, diff_avg[i]);
		if (diff_avg[i] < AW933XX_DIFF_PROX_MIN || diff_avg[i] > AW933XX_DIFF_PROX_MAX)
			AWLOGE(p_cap->dev, "aw933xx diff_avg[%d] = 0x%x", i, diff_avg[i]);
		if (i < len)
			diff_buf[i] = diff_avg[i];
	}
}

static ssize_t diff_approach_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	int diff_avg[AW933XX_CH_NUM_MAX];
	ssize_t len = 0;
	int i;

	memset(diff_avg, 0, sizeof(diff_avg));
	aw933xx_diff_approach(p_cap, diff_avg, AW933XX_CH_NUM_MAX);
	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		if (diff_avg[i] < AW933XX_DIFF_PROX_MIN || diff_avg[i] > AW933XX_DIFF_PROX_MAX)
			len += snprintf(buf + len, PAGE_SIZE - len,
					"aw933xx diff_avg[%d] = 0x%x\r\n", i, diff_avg[i]);
	}

	return len;
}

void aw933xx_diff_to_air(struct aw933xx_cap *p_cap, int *diff_max_buf,
		int *diff_min_buf, int len)
{
	uint32_t sample_cnt = 500;
	int diff[AW933XX_CH_NUM_MAX];
	int diff_max[AW933XX_CH_NUM_MAX];
	int diff_min[AW933XX_CH_NUM_MAX];
	int diff_to_air_vpp[AW933XX_CH_NUM_MAX];
	long long diff_sum[AW933XX_CH_NUM_MAX];
	int i;

	memset(diff, 0, sizeof(diff));
	memset(diff_max, 0, sizeof(diff_max));
	memset(diff_min, 0, sizeof(diff_min));
	memset(diff_sum, 0, sizeof(diff_sum));
	memset(diff_to_air_vpp, 0, sizeof(diff_to_air_vpp));

	aw933xx_read_diff(p_cap, diff);
	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		diff[i] >>= 10;
		diff_max[i] = diff[i];
		diff_min[i] = diff[i];
	}

	while (1) {
		sample_cnt--;
		if (sample_cnt <= 0)
			break;
		aw933xx_read_diff(p_cap, diff);
		for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
			diff[i] >>= 10;
			diff_sum[i] += diff[i];
			if (diff_max[i] < diff[i])
				diff_max[i] = diff[i];
			if (diff_min[i] > diff[i])
				diff_min[i] = diff[i];
		}
		usleep_range(10000, 10010);
	}
	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		diff_to_air_vpp[i] = diff_max[i] - diff_min[i];
		AWLOGI(p_cap->dev, "aw933xx diff_to_air_vpp[%d] = 0x%x", i, diff_to_air_vpp[i]);
		AWLOGI(p_cap->dev, "aw933xx diff_max[%d] = 0x%x", i, diff_max[i]);
		AWLOGI(p_cap->dev, "aw933xx diff_min[%d] = 0x%x", i, diff_min[i]);
		if (i < len) {
			diff_max_buf[i] = diff_max[i];
			diff_min_buf[i] = diff_min[i];
		}
	}
	AWLOGI(p_cap->dev, "leave");
}

static ssize_t diff_to_air_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	int diff_max[AW933XX_CH_NUM_MAX];
	int diff_min[AW933XX_CH_NUM_MAX];
	ssize_t len = 0;
	int i;

	memset(diff_max, 0, sizeof(diff_max));
	memset(diff_min, 0, sizeof(diff_min));
	aw933xx_diff_to_air(p_cap, diff_max, diff_min, AW933XX_CH_NUM_MAX);
	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		len += snprintf(buf + len, PAGE_SIZE - len,
				"aw933xx diff_max[%d] = 0x%x, aw933xx diff_min[%d] = 0x%x\r\n",
				i, diff_max[i], i, diff_min[i]);
	}

	return len;
}
/******************* cap test end *************************/

// awrw start
static int32_t aw933xx_awrw_data_analysis(struct aw933xx_cap *p_cap, const char *buf, uint8_t len)
{
	uint32_t i = 0;
	uint8_t data_temp[2] = {0};
	uint8_t index = 0;
	uint32_t tranfar_data_temp = 0;
	uint32_t theory_len = len * AW933XX_AWRW_DATA_WIDTH + AW933XX_AWRW_OffSET;
	uint32_t actual_len = strlen(buf);

	AWLOGE(p_cap->dev, "enter");

	if (theory_len != actual_len) {
		AWLOGE(p_cap->dev, "error theory_len = %d actual_len = %d", theory_len, actual_len);
		return -AW_ERR;
	}

	for (i = 0; i < len * AW933XX_AWRW_DATA_WIDTH; i += AW933XX_AWRW_DATA_WIDTH) {
		data_temp[0] = buf[AW933XX_AWRW_OffSET + i + AW933XX_DATA_OffSET_2];
		data_temp[1] = buf[AW933XX_AWRW_OffSET + i + AW933XX_DATA_OffSET_3];

		if (sscanf(data_temp, "%02x", &tranfar_data_temp) == 1) {
			p_cap->awrw_info.p_i2c_tranfar_data[index] = (uint8_t)tranfar_data_temp;
			AWLOGE(p_cap->dev, "tranfar_data = 0x%2x",
				   p_cap->awrw_info.p_i2c_tranfar_data[index]);
		}
		index++;
	}

	return 0;
}

static int32_t aw933xx_awrw_write(struct aw933xx_cap *p_cap, const char *buf)
{
	int32_t ret = 0;
	uint8_t *w_buf;
	uint8_t write_nums, last_nums;
	uint32_t addr_temp;
	uint32_t data_len;
	int32_t i;

	ret = aw933xx_awrw_data_analysis(p_cap, buf, p_cap->awrw_info.i2c_tranfar_data_len);
	if (ret == 0) {
		w_buf = devm_kzalloc(p_cap->dev, p_cap->awrw_info.addr_len + AW933XX_I2C_TRANS_ONE_PACK_SIZE, GFP_KERNEL);
		if (w_buf == NULL) {
			AWLOGE(p_cap->dev, "devm_kzalloc error");
			return -AW_ERR;
		}
		data_len = p_cap->awrw_info.i2c_tranfar_data_len - p_cap->awrw_info.addr_len;
		write_nums =  data_len / AW933XX_I2C_TRANS_ONE_PACK_SIZE;
		last_nums = data_len % AW933XX_I2C_TRANS_ONE_PACK_SIZE;
		AWLOGI(p_cap->dev, "write_nums is %d, last_nums:%d", write_nums, last_nums);
		addr_temp = p_cap->awrw_info.p_i2c_tranfar_data[0] << 8 |
			p_cap->awrw_info.p_i2c_tranfar_data[1];
		for (i = 0; i < write_nums; i++) {
			w_buf[0] = addr_temp >> 8;
			w_buf[1] = addr_temp & 0xFF;
			memcpy(w_buf + 2, p_cap->awrw_info.p_i2c_tranfar_data +
					2 + i * AW933XX_I2C_TRANS_ONE_PACK_SIZE,
					AW933XX_I2C_TRANS_ONE_PACK_SIZE);
			aw933xx_i2c_write_seq(p_cap->i2c, w_buf,
					p_cap->awrw_info.addr_len + AW933XX_I2C_TRANS_ONE_PACK_SIZE);
			memset(w_buf, 0, p_cap->awrw_info.addr_len + AW933XX_I2C_TRANS_ONE_PACK_SIZE);
			addr_temp += AW933XX_I2C_TRANS_ONE_PACK_SIZE;
		}
		if (last_nums) {
			w_buf[0] = addr_temp >> 8;
			w_buf[1] = addr_temp & 0xFF;
			memcpy(w_buf + 2, p_cap->awrw_info.p_i2c_tranfar_data +
					2 + write_nums * AW933XX_I2C_TRANS_ONE_PACK_SIZE,
					last_nums);
			aw933xx_i2c_write_seq(p_cap->i2c, w_buf,
					p_cap->awrw_info.addr_len + last_nums);
		}
		devm_kfree(p_cap->dev, w_buf);
	}

	return ret;
}

static int32_t aw933xx_awrw_read(struct aw933xx_cap *p_cap, const char *buf)
{
	int32_t ret = 0;
	uint8_t *p_buf = p_cap->awrw_info.p_i2c_tranfar_data + p_cap->awrw_info.addr_len;
	uint32_t len = (uint16_t)(p_cap->awrw_info.data_len * p_cap->awrw_info.reg_num);
	uint8_t *r_buf;
	uint8_t read_nums, last_nums;
	uint32_t addr_temp;
	uint8_t addr_tx[2];
	int32_t i;

	ret = aw933xx_awrw_data_analysis(p_cap, buf, p_cap->awrw_info.addr_len);
	if (ret == 0) {
		AWLOGI(p_cap->dev, "len is %d", (p_cap->awrw_info.data_len * p_cap->awrw_info.reg_num));
		r_buf = devm_kzalloc(p_cap->dev, len, GFP_KERNEL);
		if (r_buf == NULL) {
			AWLOGE(p_cap->dev, "devm_kzalloc error");
			return -AW_ERR;
		}
		read_nums = len / AW933XX_I2C_TRANS_ONE_PACK_SIZE;
		last_nums = len % AW933XX_I2C_TRANS_ONE_PACK_SIZE;
		AWLOGI(p_cap->dev, "read_nums is %d, last_nums:%d", read_nums, last_nums);
		addr_temp = p_cap->awrw_info.p_i2c_tranfar_data[0] << 8 |
			p_cap->awrw_info.p_i2c_tranfar_data[1];
		AWLOGI(p_cap->dev, "addr_temp is 0x%04X", addr_temp);
		for (i = 0; i < read_nums; i++) {
			addr_tx[0] = addr_temp >> 8;
			addr_tx[1] = addr_temp & 0xFF;
			ret = aw933xx_i2c_read_seq(p_cap->i2c,
					addr_tx,
					p_cap->awrw_info.addr_len,
					r_buf + AW933XX_I2C_TRANS_ONE_PACK_SIZE * i,
					AW933XX_I2C_TRANS_ONE_PACK_SIZE);
			addr_temp += AW933XX_I2C_TRANS_ONE_PACK_SIZE;
		}
		if (last_nums) {
			addr_tx[0] = addr_temp >> 8;
			addr_tx[1] = addr_temp & 0xFF;
			ret = aw933xx_i2c_read_seq(p_cap->i2c,
					addr_tx,
					p_cap->awrw_info.addr_len,
					r_buf + AW933XX_I2C_TRANS_ONE_PACK_SIZE * read_nums,
					last_nums);
		}


		memcpy(p_cap->awrw_info.p_i2c_tranfar_data + p_cap->awrw_info.addr_len, r_buf, len);
		devm_kfree(p_cap->dev, r_buf);

		if (ret != AW_OK)
			memset(p_buf, 0xff, len);
	}

	return ret;
}

static int32_t aw933xx_awrw_get_func(struct aw933xx_cap *p_cap, char *buf)
{
	uint32_t len = 0;
	uint i = 0;

	if (p_cap->awrw_info.p_i2c_tranfar_data == NULL) {
		AWLOGE(p_cap->dev, "p_i2c_tranfar_data is NULL");
		return len;
	}

	if (p_cap->awrw_info.rw_flag == AW933XX_PACKAGE_RD) {
		for (i = 0; i < p_cap->awrw_info.i2c_tranfar_data_len; i++) {
			len += snprintf(buf + len, PAGE_SIZE - len, "0x%02x,",
					p_cap->awrw_info.p_i2c_tranfar_data[i]);
		}
	} else {
		for (i = 0; i < (p_cap->awrw_info.data_len) * (p_cap->awrw_info.reg_num); i++) {
			len += snprintf(buf + len, PAGE_SIZE - len, "0x%02x,",
					p_cap->awrw_info.p_i2c_tranfar_data[p_cap->awrw_info.addr_len + i]);
		}
	}
	snprintf(buf + len - 1, PAGE_SIZE - len, "\n");

	devm_kfree(p_cap->dev, p_cap->awrw_info.p_i2c_tranfar_data);
	p_cap->awrw_info.p_i2c_tranfar_data = NULL;

	return len;
}

static ssize_t awrw_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	ssize_t ret = 0;

	mutex_lock(&aw933xx_lock);

	ret = (ssize_t)aw933xx_awrw_get_func(p_cap, buf);

	mutex_unlock(&aw933xx_lock);

	return ret;
}

static int32_t aw933xx_awrw_handle(struct aw933xx_cap *p_cap, const char *buf)
{
	int32_t ret = 0;

	p_cap->awrw_info.i2c_tranfar_data_len = p_cap->awrw_info.addr_len +
		p_cap->awrw_info.data_len *
		p_cap->awrw_info.reg_num;

	if (p_cap->awrw_info.p_i2c_tranfar_data != NULL) {
		devm_kfree(p_cap->dev, p_cap->awrw_info.p_i2c_tranfar_data);
		p_cap->awrw_info.p_i2c_tranfar_data = NULL;
	}

	p_cap->awrw_info.p_i2c_tranfar_data = devm_kzalloc(p_cap->dev,
			p_cap->awrw_info.i2c_tranfar_data_len, GFP_KERNEL);
	if (p_cap->awrw_info.p_i2c_tranfar_data == NULL) {
		AWLOGE(p_cap->dev, "devm_kzalloc error");
		return -AW_ERR;
	}

	if (p_cap->awrw_info.rw_flag == AW933XX_I2C_WR) {
		ret = aw933xx_awrw_write(p_cap, buf);
		if (ret != 0)
			AWLOGE(p_cap->dev, "awrw_write error");
		if (p_cap->awrw_info.p_i2c_tranfar_data != NULL) {
			devm_kfree(p_cap->dev, p_cap->awrw_info.p_i2c_tranfar_data);
			p_cap->awrw_info.p_i2c_tranfar_data = NULL;
		}
	} else if (p_cap->awrw_info.rw_flag == AW933XX_I2C_RD) {
		ret = aw933xx_awrw_read(p_cap, buf);
		if (ret != 0)
			AWLOGE(p_cap->dev, "awrw_read error");
	} else {
		return -AW_ERR;
	}

	return AW_OK;
}

static int32_t aw933xx_awrw_set_func(struct aw933xx_cap *p_cap, const char *buf)
{
	uint32_t rw_flag = 0;
	uint32_t addr_bytes = 0;
	uint32_t data_bytes = 0;
	uint32_t package_nums = 0;
	uint32_t reg_num = 0;
	uint32_t i = 0;
	uint32_t j = 0;
	uint32_t addr_tmp = 0;
	uint32_t buf_index0 = 0;
	uint32_t buf_index1 = 0;
	uint32_t r_buf_len = 0;
	uint32_t tr_offset = 0;
	uint8_t addr[4] = {0};
	uint32_t theory_len = 0;
	uint32_t actual_len = 0;

	// step1: Parse frame header
	if (sscanf(buf, "0x%02x 0x%02x 0x%02x ", &rw_flag, &addr_bytes, &data_bytes) != 3) {
		AWLOGE(p_cap->dev, "sscanf0 parse error!");
		return -AW_ERR;
	}
	p_cap->awrw_info.rw_flag = (uint8_t)rw_flag;
	p_cap->awrw_info.addr_len = (uint8_t)addr_bytes;
	p_cap->awrw_info.data_len = (uint8_t)data_bytes;

	if (addr_bytes > 4) {
		return -AW_ERR;
		AWLOGE(p_cap->dev, "para error!");
	}

	if ((rw_flag == AW933XX_I2C_WR) || (rw_flag == AW933XX_I2C_RD)) {
		if (sscanf(buf + AW933XX_OFFSET_LEN, "0x%02x ", &reg_num) != 1) {
			AWLOGE(p_cap->dev, "sscanf1 parse error!");
			return -AW_ERR;
		}
		p_cap->awrw_info.reg_num = (uint8_t)reg_num;
		aw933xx_awrw_handle(p_cap, buf);
	} else if (rw_flag == AW933XX_PACKAGE_RD) {
		// step2: Get number of packages
		if (sscanf(buf + AW933XX_OFFSET_LEN, "0x%02x ", &package_nums) != 1) {
			AWLOGE(p_cap->dev, "sscanf2 parse error!");
			return -AW_ERR;
		}
		theory_len = AW933XX_OFFSET_LEN + AW933XX_AWRW_DATA_WIDTH +
			package_nums * (AW933XX_AWRW_DATA_WIDTH +
					AW933XX_AWRW_DATA_WIDTH * addr_bytes);
		actual_len = strlen(buf);
		//	AWLOGE(p_cap->dev, "theory_len:%d, actual_len:%d", theory_len, actual_len);
		if (theory_len != actual_len) {

			AWLOGE(p_cap->dev, "theory_len:%d, actual_len:%d error!", theory_len, actual_len);
			return -AW_ERR;
		}

		// step3: Get the size of read data and apply for space
		//	AWLOGE(p_cap->dev, "package_nums:%d", package_nums);
		for (i = 0; i < package_nums; i++) {
			buf_index0 = AW933XX_OFFSET_LEN + AW933XX_AWRW_DATA_WIDTH +
				(AW933XX_AWRW_DATA_WIDTH * addr_bytes + AW933XX_AWRW_DATA_WIDTH) * i;
			if (sscanf(buf + buf_index0, "0x%02x", &reg_num) != 1) {
				AWLOGE(p_cap->dev, "sscanf3 parse error!");
				return -AW_ERR;
			}
			// AWLOGE(p_cap->dev, "reg_num:%d", reg_num);
			r_buf_len += reg_num * data_bytes;
		}

		//	AWLOGE(p_cap->dev, "r_buf_len:%d", r_buf_len);
		p_cap->awrw_info.i2c_tranfar_data_len = r_buf_len;

		if (p_cap->awrw_info.p_i2c_tranfar_data != NULL) {
			devm_kfree(p_cap->dev, p_cap->awrw_info.p_i2c_tranfar_data);
			p_cap->awrw_info.p_i2c_tranfar_data = NULL;
		}
		p_cap->awrw_info.p_i2c_tranfar_data = devm_kzalloc(p_cap->dev,
				r_buf_len, GFP_KERNEL);
		if (p_cap->awrw_info.p_i2c_tranfar_data == NULL) {
			AWLOGE(p_cap->dev, "devm_kzalloc error");
			return -AW_ERR;
		}

		// step3: Resolve register address and read data in packets
		for (i = 0; i < package_nums; i++) {
			buf_index0 = AW933XX_OFFSET_LEN + AW933XX_AWRW_DATA_WIDTH +
				(AW933XX_AWRW_DATA_WIDTH * addr_bytes + AW933XX_AWRW_DATA_WIDTH) * i;
			if (sscanf(buf + buf_index0, "0x%02x", &reg_num) != 1) {
				AWLOGE(p_cap->dev, "sscanf4 parse error!");
				return -AW_ERR;
			}

			for (j = 0; j < addr_bytes; j += 1) {
				buf_index1 = buf_index0 + AW933XX_AWRW_DATA_WIDTH +
					(j * AW933XX_AWRW_DATA_WIDTH);
				// AWLOGE(p_cap->dev, "buf_index1 = %d", buf_index1);
				if (sscanf(buf + buf_index1, "0x%02x", &addr_tmp) == 1) {
					addr[j] = (uint8_t)addr_tmp;
					// AWLOGE(p_cap->dev, "tranfar_data = 0x%2x", addr[j]);
				} else {
					AWLOGE(p_cap->dev, "sscanf5 parse error!");
					return -AW_ERR;
				}
			}
			//	AWLOGE(p_cap->dev, "tr_offset = %d", tr_offset);
			aw933xx_i2c_read_seq(p_cap->i2c,
					addr,
					addr_bytes,
					p_cap->awrw_info.p_i2c_tranfar_data + tr_offset,
					(uint16_t)(data_bytes * reg_num));
			tr_offset += data_bytes * reg_num;
		}
	}

	return AW_OK;
}

static ssize_t
awrw_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	mutex_lock(&aw933xx_lock);

	aw933xx_awrw_set_func(p_cap, buf);

	mutex_unlock(&aw933xx_lock);

	return count;
}

// offset node start
static int32_t aw933xx_get_signed_cap(struct aw933xx_cap *p_cap, uint16_t reg_addr)
{
	uint32_t reg_data = 0;
	int32_t off_f = 0;
	uint32_t off_c = 0;
	uint32_t off_m = 0;
	uint32_t off_m_bit = 0;
	uint32_t off_c_bit = 0;
	int32_t s_ofst_c = 0;
	uint8_t i = 0;

	aw933xx_i2c_read(p_cap->i2c, reg_addr, &reg_data);

	off_f = ((reg_data >> AW_BIT16) & ONE_WORD) * AW933XX_STEP_LEN_UNSIGNED_CAP_FINE_ADJ;
	off_c = (reg_data >> AW_BIT8) & ONE_WORD;
	off_m = reg_data & ONE_WORD;

	for (i = 0; i < 8; i++) {
		off_m_bit = (off_m >> i) & 0x01;
		off_c_bit = (off_c >> i) & 0x01;
		s_ofst_c += ((1 - 2 * off_m_bit) * off_c_bit * aw933xx_sar_pow2(i)) *
			AW933XX_STEP_LEN_UNSIGNED_CAP_ROUGH_ADJ;
	}

	return (s_ofst_c + off_f);
}

static uint32_t aw933xx_get_unsigned_cap(struct aw933xx_cap *p_cap, uint16_t reg_addr)
{
	uint32_t reg_data = 0;
	uint32_t rough = 0;
	uint32_t fine = 0;

	aw933xx_i2c_read(p_cap->i2c, reg_addr, &reg_data);

	rough = ((reg_data >> AW_BIT8) & ONE_WORD) * AW933XX_STEP_LEN_UNSIGNED_CAP_ROUGH_ADJ;
	fine = ((reg_data >> AW_BIT16) & ONE_WORD) * AW933XX_STEP_LEN_UNSIGNED_CAP_FINE_ADJ;

	return (rough + fine);
}

static ssize_t aw933xx_get_cap_offset(struct aw933xx_cap *p_cap, char *buf)
{
	ssize_t len = 0;
	uint32_t reg_data = 0;
	uint32_t mode = 0xff;
	uint32_t i = 0;
	uint32_t cap_ofst = 0;
	int32_t signed_cap_ofst = 0;
	uint32_t tmp = 0;

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		aw933xx_i2c_read(p_cap->i2c,
				REG_AFESOFTCFG0_CH0 +
				i * (REG_AFESOFTCFG0_CH1 - REG_AFESOFTCFG0_CH0),
				&reg_data);
		mode = reg_data & 0x0ff;
		switch (mode) {
		case AW933XX_UNSIGNED_CAP: // self-capacitance mode unsigned cail
			cap_ofst = aw933xx_get_unsigned_cap(p_cap,
					REG_AFECFG1_CH0 + i * (REG_AFECFG1_CH1 - REG_AFECFG1_CH0));
			// Because it has been expanded by 1000 times before,
			// the accuracy of removing mul's expansion loss can be ignored
			AWLOGE(p_cap->dev, "cap_ofst = %d", cap_ofst);
			len += snprintf(buf + len, PAGE_SIZE - len,
					"unsigned cap ofst ch%u: %u.%u pf\r\n",
					i,
					cap_ofst / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE,
					cap_ofst % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE);
			break;
		case AW933XX_SIGNED_CAP: // self-capacitance mode signed cail
			signed_cap_ofst = aw933xx_get_signed_cap(p_cap,
					REG_AFECFG1_CH0 + i * (REG_AFECFG1_CH1 - REG_AFECFG1_CH0));
			AWLOGE(p_cap->dev, "cap_ofst = 0x%x", signed_cap_ofst);
			if (signed_cap_ofst < 0) {
				tmp = -signed_cap_ofst;
				AWLOGE(p_cap->dev, "cap_ofst2 = 0x%x", signed_cap_ofst);
				len += snprintf(buf + len, PAGE_SIZE - len,
						"signed cap ofst ch%u: -%u.%upf\r\n",
						i,
						tmp / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE,
						tmp % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE);
			} else {
				AWLOGE(p_cap->dev, "cap_ofst2 = 0x%x", signed_cap_ofst);
				len += snprintf(buf + len, PAGE_SIZE - len,
						"signed cap ofst ch%u: %d.%dpf\r\n",
						i,
						signed_cap_ofst / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE,
						signed_cap_ofst % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE);
			}
			break;
		case AW933XX_MUTUAL_CAP: // mutual-capacitance mode
			signed_cap_ofst = aw933xx_get_signed_cap(p_cap,
					REG_AFECFG1_CH0 + i * (REG_AFECFG1_CH1 - REG_AFECFG1_CH0));
			AWLOGE(p_cap->dev, "cap_ofst = 0x%x", signed_cap_ofst);
			if (signed_cap_ofst < 0) {
				tmp = -signed_cap_ofst;
				AWLOGE(p_cap->dev, "cap_ofst2 = 0x%x", signed_cap_ofst);
				len += snprintf(buf + len, PAGE_SIZE - len,
						"signed cap ofst ch%u: -%u.%upf\r\n",
						i,
						tmp / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE,
						tmp % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE);
			} else {
				AWLOGE(p_cap->dev, "cap_ofst2 = 0x%x", signed_cap_ofst);
				len += snprintf(buf + len, PAGE_SIZE - len,
						"signed cap ofst ch%u: %d.%dpf\r\n",
						i,
						signed_cap_ofst / AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE,
						signed_cap_ofst % AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE);
			}
			break;
		default:
			AWLOGE(p_cap->dev, "aw933xx ofst error 0x%x", reg_data & 0x0f);
			break;
		}
	}
	return len;
}

static ssize_t
offset_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	return aw933xx_get_cap_offset(p_cap, buf);
}
// offset node end

// aot node start
static void aw933xx_aot(struct aw933xx_cap *p_cap)
{
	aw933xx_i2c_write_bits(p_cap->i2c, REG_SCANCTRL1, ~0xfff, 0xfff);
}

static ssize_t
aot_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t cali_flag = 0;

	if (kstrtouint(buf, 0, &cali_flag) != 0)
		return count;

	if (cali_flag == AW_TRUE) {
		aw933xx_aot(p_cap);
		AWLOGE(p_cap->dev, "aot success");
	} else {
		AWLOGE(p_cap->dev, "fail to set aot cali");
	}

	return count;
}

static ssize_t aw933xx_operation_mode_get(struct aw933xx_cap *p_cap, char *buf)
{
	ssize_t len = 0;

	if (p_cap->last_mode == AW933XX_ACTIVE_MODE)
		len += snprintf(buf + len, PAGE_SIZE - len, "operation mode: Active\n");
	else if (p_cap->last_mode == AW933XX_SLEEP_MODE)
		len += snprintf(buf + len, PAGE_SIZE - len, "operation mode: Sleep\n");
	else if (p_cap->last_mode == AW933XX_DEEPSLEEP_MODE)
		len += snprintf(buf + len, PAGE_SIZE - len, "operation mode: DeepSleep\n");
	else
		len += snprintf(buf + len, PAGE_SIZE - len, "operation mode: Unconfirmed\n");

	return len;
}

static ssize_t mode_operation_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t len = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	len = aw933xx_operation_mode_get(p_cap, buf);

	return len;
}

static ssize_t mode_operation_store(struct device *dev, struct device_attribute *attr,
									const char *buf, size_t count)
{
	uint32_t mode = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	if (kstrtouint(buf, 0, &mode) != 0) {
		AWLOGE(p_cap->dev, "kstrtouint parse err");
		return count;
	}
	AWLOGE(p_cap->dev, "set mode to %u", mode);
	aw933xx_mode_set(p_cap, mode);

	return count;
}

// aot node end

// set chip Soft reset
void aw933xx_soft_reset(struct aw933xx_cap *p_cap)
{
	aw933xx_i2c_write(p_cap->i2c, REG_SA_RSTNALL, AW933XX_SOFT_RST_EN);
	msleep(AW933XX_RST_DELAY_MS);
}

static ssize_t
soft_rst_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	uint32_t flag = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	if (kstrtouint(buf, 0, &flag) != 0) {
		AWLOGE(p_cap->dev, "kstrtouint parse err");
		return count;
	}

	if (flag == AW_TRUE)
		aw933xx_soft_reset(p_cap);
	AWLOGE(p_cap->dev, "soft reset ok");

	return count;
}

// chip reset end

// reg node start

static ssize_t reg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	ssize_t len = 0;
	uint16_t i = 0;
	uint32_t reg_data = 0;
	int32_t ret = 0;
	uint8_t reg_rd_access = 0;

	if (p_cap->p_reg_list == NULL) {
		AWLOGE(p_cap->dev, "reg list is null");
		return len;
	}

	reg_rd_access = p_cap->p_reg_list->reg_rd_access;

	for (i = 0; i < p_cap->p_reg_list->reg_num; i++) {
		if (p_cap->p_reg_list->reg_perm[i].rw & reg_rd_access) {
			ret = aw933xx_i2c_read(p_cap->i2c, p_cap->p_reg_list->reg_perm[i].reg,
					&reg_data);
			if (ret < 0)
				len += snprintf(buf + len, PAGE_SIZE - len,
						"i2c read error ret = %d\n", ret);
			len += snprintf(buf + len, PAGE_SIZE - len,
					"%x,%x\n",
					p_cap->p_reg_list->reg_perm[i].reg,
					reg_data);
		}
	}
	AWLOGE(p_cap->dev, "len %d", (int)len);

	return len;
}

static ssize_t
reg_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	uint16_t i = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t databuf[2] = {0, 0};
	uint8_t reg_wd_access = 0;

	if (p_cap->p_reg_list == NULL) {
		AWLOGE(p_cap->dev, "AW_INVALID_PARA");
		return count;
	}

	reg_wd_access = p_cap->p_reg_list->reg_wd_access;

	if (sscanf(buf, "%x %x", &databuf[0], &databuf[1]) != 2)
		return count;

	for (i = 0; i < p_cap->p_reg_list->reg_num; i++) {
		if ((uint16_t)databuf[0] == p_cap->p_reg_list->reg_perm[i].reg) {
			if (p_cap->p_reg_list->reg_perm[i].rw & reg_wd_access) {
				aw933xx_i2c_write(p_cap->i2c,
						(uint16_t)databuf[0], (uint32_t)databuf[1]);
			}
			break;
		}
	}

	return count;
}

static void aw933xx_wear_open_cali(struct aw933xx_cap *p_cap, uint32_t *mode_cfg_wear0, uint32_t *mode_cfg_wear1)
{
	uint32_t modecfg_wear0, modecfg_wear1;

	aw933xx_i2c_read(p_cap->i2c, REG_MODECFG_WEAR0, &modecfg_wear0);
	*mode_cfg_wear0 = modecfg_wear0;
	aw933xx_i2c_write(p_cap->i2c, REG_MODECFG_WEAR0, modecfg_wear0 & (~0x000f));

	aw933xx_i2c_read(p_cap->i2c, REG_MODECFG_WEAR1, &modecfg_wear1);
	*mode_cfg_wear1 = modecfg_wear1;
	aw933xx_i2c_write(p_cap->i2c, REG_MODECFG_WEAR1, modecfg_wear1 & (~0x000f));

	aw933xx_aot(p_cap);
	msleep(500);

	aw933xx_i2c_write(p_cap->i2c, REG_MODECFG_WEAR0, modecfg_wear0);
	aw933xx_i2c_write(p_cap->i2c, REG_MODECFG_WEAR1, modecfg_wear1);
}

static int32_t aw933xx_wear_open_data_init(struct aw933xx_cap *p_cap)
{
	struct aw933xx_flash_data flash_data = p_cap->flash_data;
	int32_t ret = -AW_ERR;
	uint32_t wear_ch_wear0 = 0, wear_ch_ref_wear0 = 0, wear_ch_wear1 = 0,
			wear_ch_ref_wear1 = 0;
	uint32_t mode_cfg_wear0 = 0, mode_cfg_wear1 = 0;
	uint16_t offset_det_wear0_addr = 0, offset_ref_wear0_addr = 0,
				raw_data_det_wear0_addr = 0, raw_data_ref_wear0_addr = 0;
	uint16_t offset_det_wear1_addr = 0, offset_ref_wear1_addr = 0,
				raw_data_det_wear1_addr = 0, raw_data_ref_wear1_addr = 0;

	aw933xx_wear_open_cali(p_cap, &mode_cfg_wear0, &mode_cfg_wear1);

	wear_ch_wear0 = (mode_cfg_wear0 & 0x00f0) >> 4;
	wear_ch_ref_wear0 = (mode_cfg_wear0 & 0x0f00) >> 8;

	wear_ch_wear1 = (mode_cfg_wear1 & 0x00f0) >> 4;
	wear_ch_ref_wear1 = (mode_cfg_wear1 & 0x0f00) >> 8;

	AWLOGD(p_cap->dev, "mode_cfg_wear0 = %08x, mode_cfg_wear1= %08x ", mode_cfg_wear0, mode_cfg_wear1);

	AWLOGD(p_cap->dev, "wear_ch_wear0 = %08x, wear_ch_ref_wear0 = %08x wear_ch_wear1= %08x wear_ch_ref_wear1 =%08x",
		wear_ch_wear0, wear_ch_ref_wear0, wear_ch_wear1, wear_ch_ref_wear1);

	offset_det_wear0_addr = REG_OFFSET_DET_WEAR0 + wear_ch_wear0 * REG_WEAR_OPEN_STEP;
	offset_ref_wear0_addr = REG_OFFSET_DET_WEAR0 + wear_ch_ref_wear0 * REG_WEAR_OPEN_STEP;
	raw_data_det_wear0_addr = REG_RAW_DATA_DET_WEAR0 + wear_ch_wear0 * REG_WEAR_OPEN_STEP;
	raw_data_ref_wear0_addr = REG_RAW_DATA_DET_WEAR0 + wear_ch_ref_wear0 * REG_WEAR_OPEN_STEP;

	AWLOGD(p_cap->dev, "offset_det_wear0_addr = %08x, offset_ref_wear0_addr= %08x, raw_data_det_wear0_addr = %08x, raw_data_ref_wear0_addr = %08x",
			offset_det_wear0_addr, offset_ref_wear0_addr, raw_data_det_wear0_addr, raw_data_ref_wear0_addr);

	offset_det_wear1_addr = REG_OFFSET_DET_WEAR0 + wear_ch_wear1 * REG_WEAR_OPEN_STEP;
	offset_ref_wear1_addr = REG_OFFSET_DET_WEAR0 + wear_ch_ref_wear1 * REG_WEAR_OPEN_STEP;
	raw_data_det_wear1_addr = REG_RAW_DATA_DET_WEAR0 + wear_ch_wear1 * REG_WEAR_OPEN_STEP;
	raw_data_ref_wear1_addr = REG_RAW_DATA_DET_WEAR0 + wear_ch_ref_wear1 * REG_WEAR_OPEN_STEP;

	AWLOGD(p_cap->dev, "offset_det_wear1_addr = %08x, offset_ref_wear1_addr= %08x, raw_data_det_wear1_addr = %08x, raw_data_ref_wear1_addr = %08x",
			offset_det_wear1_addr, offset_ref_wear1_addr, raw_data_det_wear1_addr, raw_data_ref_wear1_addr);

	aw933xx_i2c_read(p_cap->i2c, offset_det_wear0_addr, &flash_data.flash_wear0[0]);
	aw933xx_i2c_read(p_cap->i2c, offset_ref_wear0_addr, &flash_data.flash_wear0[1]);
	aw933xx_i2c_read(p_cap->i2c, raw_data_det_wear0_addr, &flash_data.flash_wear0[2]);
	aw933xx_i2c_read(p_cap->i2c, raw_data_ref_wear0_addr, &flash_data.flash_wear0[3]);

	AWLOGD(p_cap->dev, "offset_det_wear0_value = %08x, offset_ref_wear0_value= %08x, raw_data_det_wear0_value = %08x, raw_data_ref_wear0_value = %08x",
			flash_data.flash_wear0[0], flash_data.flash_wear0[1], flash_data.flash_wear0[2], flash_data.flash_wear0[3]);

	aw933xx_i2c_read(p_cap->i2c, offset_det_wear1_addr, &flash_data.flash_wear1[0]);
	aw933xx_i2c_read(p_cap->i2c, offset_ref_wear1_addr, &flash_data.flash_wear1[1]);
	aw933xx_i2c_read(p_cap->i2c, raw_data_det_wear1_addr, &flash_data.flash_wear1[2]);
	aw933xx_i2c_read(p_cap->i2c, raw_data_ref_wear1_addr, &flash_data.flash_wear1[3]);
	AWLOGD(p_cap->dev, "offset_det_wear1_value = %08x, offset_ref_wear1_value= %08x, raw_data_det_wear1_value = %08x, raw_data_ref_wear1_value = %08x",
			flash_data.flash_wear1[0], flash_data.flash_wear1[1], flash_data.flash_wear1[2], flash_data.flash_wear1[3]);

	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_DET_WEAR0, flash_data.flash_wear0[0]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_REF_WEAR0, flash_data.flash_wear0[1]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_DET_WEAR0, flash_data.flash_wear0[2]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_REF_WEAR0, flash_data.flash_wear0[3]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_DET_WEAR1, flash_data.flash_wear1[0]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_OFFSET_REF_WEAR1, flash_data.flash_wear1[1]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_DET_WEAR1, flash_data.flash_wear1[2]);
	aw933xx_i2c_write(p_cap->i2c, REG_LEARN_RAW_DATA_REF_WEAR1, flash_data.flash_wear1[3]);

	ret = aw933xx_flash_write(p_cap, &flash_data);
	if (ret == AW_OK)
		AWLOGD(p_cap->dev, "flash write ok");
	else
		AWLOGE(p_cap->dev, "flash write err");

	return (ret == AW_OK) ? AW_OK : AW_ERR;
}


static ssize_t wear_flash_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	uint32_t ret = -1;
	uint32_t databuf[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	if (sscanf(buf, "%x %x %x %x %x %x %x %x", &databuf[0], &databuf[1], &databuf[2], &databuf[3], &databuf[4],
		 &databuf[5], &databuf[6], &databuf[7]) != 8)
		return count;

	if (p_cap->dts_info.wear_open_enable) {
		p_cap->flash_data.flash_wear0[0] = databuf[0];
		p_cap->flash_data.flash_wear0[1] = databuf[1];
		p_cap->flash_data.flash_wear0[2] = databuf[2];
		p_cap->flash_data.flash_wear0[3] = databuf[3];

		p_cap->flash_data.flash_wear1[0] = databuf[4];
		p_cap->flash_data.flash_wear1[1] = databuf[5];
		p_cap->flash_data.flash_wear1[2] = databuf[6];
		p_cap->flash_data.flash_wear1[3] = databuf[7];

		ret = aw933xx_flash_write(p_cap, &p_cap->flash_data);
		if (ret)
			AWLOGE(p_cap->dev, "flash write error");
	}

	return count;
}

static ssize_t wear_open_data_init_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t wear_open_data_init_flag = 0;

	if (kstrtouint(buf, 0, &wear_open_data_init_flag) < 0)
		return count;

	if (p_cap->dts_info.wear_open_enable) {
		if (wear_open_data_init_flag == AW_TRUE)
			aw933xx_wear_open_data_init(p_cap);
		else
			AWLOGE(p_cap->dev, "fail to set aot cali");
	}

	return count;
}

static ssize_t wear_open_aot_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t wear_open_cali = 0, mode_cfg_wear0 = 0, mode_cfg_wear1 = 0;

	if (kstrtouint(buf, 0, &wear_open_cali) < 0)
		return count;

	if (p_cap->dts_info.wear_open_enable) {
		if (wear_open_cali == AW_TRUE) {
			aw933xx_wear_open_cali(p_cap, &mode_cfg_wear0, &mode_cfg_wear1);
			AWLOGI(p_cap->dev, "mode_cfg_wear0 %08x, mode_cfg_wear1 %08x", mode_cfg_wear0, mode_cfg_wear1);
		} else {
			AWLOGE(p_cap->dev, "fail to set aot cali");
		}
	}

	return count;
}

//aot: Auto-Offset-Tuning
static ssize_t wear_auto_learn_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t wear_learn_flag = 0;

	if (kstrtouint(buf, 0, &wear_learn_flag) < 0)
		return count;

	if (p_cap->dts_info.wear_open_enable) {
		if (wear_learn_flag == AW_TRUE)
			aw933xx_i2c_write(p_cap->i2c, REG_CMD, AW933XX_WEAR_AUTO_LEARN_MODE);
		else
			AWLOGE(p_cap->dev, "wear fail to auto learn ");
	}

	return count;
}

static ssize_t
update_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	uint32_t flag = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	if (kstrtouint(buf, 0, &flag) != 0) {
		AWLOGE(p_cap->dev, "kstrtouint parse error");
		return count;
	}

	if (flag == AW_TRUE) {
		aw933xx_disable_irq(p_cap);
		aw933xx_update_no_wait(p_cap);
		aw933xx_enable_irq(p_cap);
		AWLOGE(p_cap->dev, "update code ram by node end");
	}

	return count;
}

static ssize_t ram_check_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	uint32_t flag = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	if (kstrtouint(buf, 0, &flag) != 0) {
		AWLOGE(p_cap->dev, "kstrtouint parse error");
		return count;
	}

	if (flag == AW_TRUE) {
		aw933xx_disable_irq(p_cap);
		aw933xx_check_no_wait(p_cap);
		aw933xx_enable_irq(p_cap);
		AWLOGE(p_cap->dev, "update code ram by node end");
	}

	return count;
}

static ssize_t chip_info_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	ssize_t len = 0;
	uint32_t reg_data = 0;

	len += snprintf(buf + len, PAGE_SIZE - len,
			"driver version: %s\n", AW933XX_DRIVER_VERSION);
	len += snprintf(buf + len, PAGE_SIZE - len,
			"reg_bin_load_state: %d\n", p_cap->reg_bin_load_flag);

	aw933xx_i2c_read(p_cap->i2c, REG_CHIP_ID0, &reg_data);
	len += snprintf(buf + len, PAGE_SIZE - len, "chipid is 0x%08x\n", reg_data);

	aw933xx_i2c_read(p_cap->i2c, REG_IRQEN, &reg_data);
	len += snprintf(buf + len, PAGE_SIZE - len, "REG_HOSTIRQEN is 0x%08x\n", reg_data);

	len += snprintf(buf + len, PAGE_SIZE - len,
			"code ram bin data version:0x%08x\n", p_cap->code_ram_info->bin_data_ver);
	len += snprintf(buf + len, PAGE_SIZE - len,
			"reg bin data version:0x%08x\n", p_cap->reg_bin_info->bin_data_ver);

	return len;
}

static ssize_t aw933xx_get_diff(struct aw933xx_cap *p_cap, char *buf)
{
	uint32_t i = 0;
	int32_t ret = 0;
	ssize_t len = 0;
	uint32_t data = 0;
	int32_t diff_val = 0;
	const struct aw933xx_diff *diff = p_cap->p_diff;

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		ret = aw933xx_i2c_read(p_cap->i2c, REG_DIFF_CH0 + i * AW_REG_STEP, &data);
		if (ret != AW_OK) {
			AWLOGE(p_cap->dev, "read diff err: %d", ret);
			return -AW_ERR;
		}
		diff_val = (int32_t)data / (int32_t)diff->rm_float;
		len += snprintf(buf + len, PAGE_SIZE - len, "DIFF_CH%u = %d\n", i, diff_val);
	}

	return len;
}

static ssize_t diff_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	return aw933xx_get_diff(p_cap, buf);
}


static ssize_t aw933xx_get_ch_data(struct aw933xx_cap *p_cap, char *buf)
{
	uint32_t i = 0;
	int32_t ret = 0;
	ssize_t len = 0;
	int32_t diff[AW933XX_CH_NUM_MAX] = {0};
	int32_t raw[AW933XX_CH_NUM_MAX] = {0};
	int32_t valid[AW933XX_CH_NUM_MAX] = {0};
	int32_t base[AW933XX_CH_NUM_MAX] = {0};

	ret = aw933xx_read_diff(p_cap, diff);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read diff err: %d", ret);
		return -AW_ERR;
	}

	ret = aw933xx_read_valid(p_cap, valid);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read valid err: %d", ret);
		return -AW_ERR;
	}

	ret = aw933xx_read_raw(p_cap, raw);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read raw err: %d", ret);
		return -AW_ERR;
	}

	ret = aw933xx_read_base(p_cap, base);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read base err: %d", ret);
		return -AW_ERR;
	}

	for (i = 0; i < AW933XX_CH_NUM_MAX; i++) {
		len += snprintf(buf + len, PAGE_SIZE - len, "ch = %u, raw = %d, valid = %d, base = %d, diff = %d\n",
			 i, raw[i] >> 10, valid[i] >> 10, base[i] >> 10, diff[i] >> 10);
	}

	return len;
}

static ssize_t ch_data_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);

	return aw933xx_get_ch_data(p_cap, buf);
}

static ssize_t wear_flash_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t ret = -1;
	ssize_t len = 0;

	if (p_cap->dts_info.wear_open_enable) {
		ret = aw933xx_flash_read(p_cap, &p_cap->flash_data);
		if (ret)
			AWLOGE(p_cap->dev, "flash read error %d", ret);

		len += snprintf(buf + len, PAGE_SIZE - len,
				"flash_wear0_0 (0x%x), flash_wear0_1 (0x%x), flash_wear0_2 (0x%x), flash_wear0_3 (0x%x) flash_wear1_0 (0x%x), flash_wear1_1 (0x%x), flash_wear1_2 (0x%x), flash_wear1_3 (0x%x)\n",
				 p_cap->flash_data.flash_wear0[0], p_cap->flash_data.flash_wear0[1], p_cap->flash_data.flash_wear0[2], p_cap->flash_data.flash_wear0[3],
				 p_cap->flash_data.flash_wear1[0], p_cap->flash_data.flash_wear1[1], p_cap->flash_data.flash_wear1[2], p_cap->flash_data.flash_wear1[3]);
	} else {
		len += snprintf(buf + len, PAGE_SIZE - len, "wear open enable disable\n");
	}

	return len;
}

static ssize_t wear_open_data_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	ssize_t len = 0;
	struct aw933xx_cap *p_cap = dev_get_drvdata(dev);
	uint32_t valid_min_air_wear0 = 0, valid_min_reg_wear0 = 0, learn_valid_list_wear0 = 0, raw_det_wear0 = 0, raw_ref_wear0 = 0;
	uint32_t valid_min_air_wear1 = 0, valid_min_reg_wear1 = 0, learn_valid_list_wear1 = 0, raw_det_wear1 = 0, raw_ref_wear1 = 0;

	if (p_cap->dts_info.wear_open_enable) {
		aw933xx_i2c_read(p_cap->i2c, REG_VALID_MIN_AIR_WEAR0, &valid_min_air_wear0);
		aw933xx_i2c_read(p_cap->i2c, REG_VALID_MIN_REG_WEAR0, &valid_min_reg_wear0);
		aw933xx_i2c_read(p_cap->i2c, REG_LEARN_VALID_LAST_WEAR0, &learn_valid_list_wear0);
		aw933xx_i2c_read(p_cap->i2c, REG_RAW_DET_WEAR0, &raw_det_wear0);
		aw933xx_i2c_read(p_cap->i2c, REG_RAW_REF_WEAR0, &raw_ref_wear0);

		aw933xx_i2c_read(p_cap->i2c, REG_VALID_MIN_AIR_WEAR1, &valid_min_air_wear1);
		aw933xx_i2c_read(p_cap->i2c, REG_VALID_MIN_REG_WEAR1, &valid_min_reg_wear1);
		aw933xx_i2c_read(p_cap->i2c, REG_LEARN_VALID_LAST_WEAR1, &learn_valid_list_wear1);
		aw933xx_i2c_read(p_cap->i2c, REG_RAW_DET_WEAR1, &raw_det_wear1);
		aw933xx_i2c_read(p_cap->i2c, REG_RAW_REF_WEAR1, &raw_ref_wear1);

		len += snprintf(buf + len, PAGE_SIZE - len,
				"valid_min_air_wear0 (0x%x), valid_min_reg_wear0 (0x%x), learn_valid_list_wear0 (0x%x), raw_det_wear0 (0x%x), raw_ref_wear0 (0x%x), valid_min_air_wear1 (0x%x), valid_min_reg_wear1 (0x%x), learn_valid_list_wear1 (0x%x), raw_det_wear1 (0x%x), raw_ref_wear1 (0x%x)\n",
				 valid_min_air_wear0, valid_min_reg_wear0, learn_valid_list_wear0, raw_det_wear0, raw_ref_wear0,
				 valid_min_air_wear0, valid_min_reg_wear0, learn_valid_list_wear0, raw_det_wear0, raw_ref_wear0);
	} else {
		len += snprintf(buf + len, PAGE_SIZE - len, "wear open enable disable\n");
	}

	return len;
}

static DEVICE_ATTR_RO(offset_cali);
static DEVICE_ATTR_RO(short_circuit_detect);
static DEVICE_ATTR_RO(diff_approach);
static DEVICE_ATTR_RO(diff_to_air);

static DEVICE_ATTR_WO(soft_rst);
static DEVICE_ATTR_WO(aot);
static DEVICE_ATTR_WO(update);
static DEVICE_ATTR_WO(ram_check);
static DEVICE_ATTR_RO(offset);
static DEVICE_ATTR_RO(diff);
static DEVICE_ATTR_RO(ch_data);
static DEVICE_ATTR_RO(chip_info);
static DEVICE_ATTR_RW(mode_operation);
static DEVICE_ATTR_RW(awrw);
static DEVICE_ATTR_RW(reg);

static DEVICE_ATTR_RW(wear_flash);
static DEVICE_ATTR_WO(wear_auto_learn);
static DEVICE_ATTR_WO(wear_open_data_init);
static DEVICE_ATTR_WO(wear_open_aot);
static DEVICE_ATTR_RO(wear_open_data);

static struct attribute *aw933xx_attributes[] = {
	&dev_attr_offset_cali.attr,
	&dev_attr_short_circuit_detect.attr,
	&dev_attr_diff_approach.attr,
	&dev_attr_diff_to_air.attr,

	&dev_attr_awrw.attr,
	&dev_attr_reg.attr,
	&dev_attr_soft_rst.attr,
	&dev_attr_aot.attr,
	&dev_attr_update.attr,
	&dev_attr_ram_check.attr,
	&dev_attr_mode_operation.attr,
	&dev_attr_offset.attr,
	&dev_attr_diff.attr,
	&dev_attr_ch_data.attr,
	&dev_attr_chip_info.attr,

	&dev_attr_wear_flash.attr,
	&dev_attr_wear_auto_learn.attr,
	&dev_attr_wear_open_data_init.attr,
	&dev_attr_wear_open_aot.attr,
	&dev_attr_wear_open_data.attr,
	NULL,
};

static const struct attribute_group aw933xx_attribute_group = {.attrs = aw933xx_attributes};

static int32_t aw933xx_create_node(struct aw933xx_cap *p_cap)
{
	AWLOGE(p_cap->dev, "enter");
	i2c_set_clientdata(p_cap->i2c, p_cap);
	return sysfs_create_group(&p_cap->i2c->dev.kobj, &aw933xx_attribute_group);
}

static void aw933xx_set_pin_out_level(struct aw933xx_cap *p_cap, uint32_t level)
{
	AWLOGE(p_cap->dev, "enter");
	if (p_cap->pinctrl.pinctrl) {
		if (level == 0)
			pinctrl_select_state(p_cap->pinctrl.pinctrl, p_cap->pinctrl.int_out_low);
		else if (level == 1)
			pinctrl_select_state(p_cap->pinctrl.pinctrl, p_cap->pinctrl.int_out_high);
	} else {
		AWLOGE(p_cap->dev, "failed set pin out :%u, uninit pinctrl", level);
	}
}

static uint32_t aw933xx_rc_irqscr(struct i2c_client *i2c)
{
	uint32_t val = 0;

	aw933xx_i2c_read(i2c, REG_IRQSRC, &val);

	return val;
}

static int32_t aw933xx_input_init(struct aw933xx_cap *p_cap)
{
	uint32_t i = 0;
	int32_t ret = 0;

	p_cap->channels_arr = devm_kzalloc(p_cap->dev,
			sizeof(struct aw933xx_channels_info) *
			AW933XX_MAX_SLD_NUMS_PLUS_WEAR,
			GFP_KERNEL);
	if (p_cap->channels_arr == NULL) {
		AWLOGE(p_cap->dev, "devm_kzalloc err");
		return -AW_ERR;
	}

	for (i = 0; i < AW933XX_MAX_SLD_NUMS_PLUS_WEAR; i++) {
		if (i == 12) /* wear input */
			snprintf(p_cap->channels_arr[i].name,
					sizeof(p_cap->channels_arr->name),
					"aw933xx_%u_wear",
					p_cap->dts_info.cap_num);
		else
			snprintf(p_cap->channels_arr[i].name,
					sizeof(p_cap->channels_arr->name),
					"aw933xx_%u_ch%u",
					p_cap->dts_info.cap_num, i);

		p_cap->channels_arr[i].last_channel_info = 0;

		if ((p_cap->dts_info.channel_use_flag >> i) & 0x01) {
			p_cap->channels_arr[i].used = AW_TRUE;
			p_cap->channels_arr[i].input = devm_input_allocate_device(p_cap->dev);
			if (p_cap->channels_arr[i].input == NULL)
				return -AW_ERR;
			p_cap->channels_arr[i].input->name = p_cap->channels_arr[i].name;
			__set_bit(EV_KEY, p_cap->channels_arr[i].input->evbit);
			__set_bit(EV_SYN, p_cap->channels_arr[i].input->evbit);
			__set_bit(ABS_DISTANCE, p_cap->channels_arr[i].input->keybit);
			/* BTN_POS_X_SLD: The key position in the X direction for sliders */
			__set_bit(ABS_X, p_cap->channels_arr[i].input->keybit);
			/* BTN_POS_Y_SLD: The key position in the Y direction for sliders */
			__set_bit(ABS_Y, p_cap->channels_arr[i].input->keybit);
			/* CLICK_NUM_SLD: Click on the number of times */
			__set_bit(ABS_Z, p_cap->channels_arr[i].input->keybit);
			input_set_abs_params(p_cap->channels_arr[i].input, ABS_X, 0, 11, 0, 0);
			input_set_abs_params(p_cap->channels_arr[i].input, ABS_Y, 0, 11, 0, 0);
			input_set_abs_params(p_cap->channels_arr[i].input, ABS_Z, 0, 100, 0, 0);
			input_set_abs_params(p_cap->channels_arr[i].input,
					ABS_DISTANCE, 0, 100, 0, 0);
			ret = input_register_device(p_cap->channels_arr[i].input);
			if (ret) {
				AWLOGE(p_cap->dev, "failed to register input device");
				return -AW_ERR;
			}
		} else {
			p_cap->channels_arr[i].used = AW_FALSE;
			p_cap->channels_arr[i].input = NULL;
		}
	}

	return AW_OK;
}

static void aw933xx_irq_free(struct aw933xx_cap *p_cap)
{
	AWLOGE(p_cap->dev, "irq auto free");
}

static void aw933xx_sldx_parse(struct aw933xx_cap *p_cap, uint32_t x, uint32_t reg)
{
	uint32_t btn_event = 0;
	uint32_t prs_event = 0;
	uint32_t sld_event = 0;
	uint32_t btn_pos_x = 0;
	uint32_t btn_pos_y = 0;

	AWLOGI(p_cap->dev, "sld %d, reg = 0x%08X", x, reg);

	prs_event = (reg >> AW933XX_PRESS_STAT_IDX) & AW933XX_PRESS_VALID_DAT;
	btn_event = (reg >> AW933XX_CLICK_STAT_IDX) & AW933XX_CLICK_VALID_DAT;
	sld_event = (reg >> AW933XX_SLIDE_STAT_IDX) & AW933XX_SLIDE_VALID_DAT;
	btn_pos_x = (reg >> AW933XX_BTN_POS_X_IDX) & AW933XX_BTN_POS_MASK;
	btn_pos_y = (reg >> AW933XX_BTN_POS_Y_IDX) & AW933XX_BTN_POS_MASK;

	AWLOGI(p_cap->dev, "prs_event = 0x%x", prs_event);
	AWLOGI(p_cap->dev, "btn_event = 0x%x", btn_event);
	AWLOGI(p_cap->dev, "sld_event = 0x%x", sld_event);

	if (btn_pos_x) {
		AWLOGI(p_cap->dev, "btn_pos_x = ch%d", btn_pos_x - 1);
		input_report_abs(p_cap->channels_arr[x].input, ABS_X,
				AW933XX_MAX_SLD_NUMS_PLUS_WEAR);
		input_report_abs(p_cap->channels_arr[x].input, ABS_X, btn_pos_x - 1);
	}

	if (btn_pos_y) {
		AWLOGI(p_cap->dev, "btn_pos_y = ch%d", btn_pos_y - 1);
		input_report_abs(p_cap->channels_arr[x].input, ABS_Y,
				AW933XX_MAX_SLD_NUMS_PLUS_WEAR);
		input_report_abs(p_cap->channels_arr[x].input, ABS_Y, btn_pos_y - 1);
	}

	if (btn_event) {
		AWLOGI(p_cap->dev, "AW933XX_EVENT_CLICK = %d", btn_event);
		p_cap->event.click = btn_event;
		input_report_abs(p_cap->channels_arr[x].input, ABS_Z,
				AW933XX_MAX_SLD_NUMS_PLUS_WEAR);
		input_report_abs(p_cap->channels_arr[x].input, ABS_Z, btn_event);
	}

	switch (prs_event) {
	case AW933XX_EVENT_PRESS:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_PRESS");
		p_cap->event.press = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 4);
		break;
	case AW933XX_EVENT_PRESS_LONG:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_PRESS_LONG");
		p_cap->event.long_press = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 5);
		break;
	case AW933XX_EVENT_PRESS_SUPER_LONG:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_PRESS_SUPER_LONG");
		p_cap->event.super_long_press = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 6);
		break;
	default:
		break;
	}

	switch (sld_event) {
	case AW933XX_EVENT_SLIDE_DIR_UP:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_SLIDE_DIR_UP");
		p_cap->event.up_wareds = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 7);
		break;
	case AW933XX_EVENT_SLIDE_DIR_DOWN:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_SLIDE_DIR_DOWN");
		p_cap->event.down_wareds = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 8);
		break;
	case AW933XX_EVENT_SLIDE_DIR_LEFT:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_SLIDE_DIR_LEFT");
		p_cap->event.left_wareds = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 9);
		break;
	case AW933XX_EVENT_SLIDE_DIR_RIGHT:
		AWLOGI(p_cap->dev, "AW933XX_EVENT_SLIDE_DIR_RIGHT");
		p_cap->event.right_wareds = 1;
		input_report_abs(p_cap->channels_arr[x].input, ABS_DISTANCE, 10);
		break;
	default:
		break;
	}
	input_sync(p_cap->channels_arr[x].input);
}

static int32_t aw933xx_sldx_read(struct aw933xx_cap *p_cap, uint32_t x, uint32_t *reg)
{
	uint32_t ret = 0;

	ret = aw933xx_i2c_read(p_cap->i2c, REG_BAR_REPORT_SLD0 + x * AW933XX_SLDX_STEP, reg);
	if (ret < 0) {
		AWLOGE(p_cap->dev, "read REG_BAR_REPORT_SLD%d error(%d)", x, ret);
		return ret;
	}

	return AW_OK;
}

static void aw933xx_wera_state_check(struct aw933xx_cap *p_cap)
{
	int32_t ret = 0;
	uint32_t reg = 0;

	ret = aw933xx_i2c_read(p_cap->i2c, REG_WEAR_STATE, &reg);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error(%d)", ret);
		return;
	}
	if (reg & AW933XX_SLIDE_WEAR_STATE_MASK) {
		AWLOGI(p_cap->dev, "AW933XX_EVENT_WEAR");
		input_report_abs(p_cap->channels_arr[12].input, ABS_DISTANCE, 1);
	} else {
		AWLOGI(p_cap->dev, "AW933XX_EVENT_UNWEAR");
		input_report_abs(p_cap->channels_arr[12].input, ABS_DISTANCE, 0);
	}
	input_sync(p_cap->channels_arr[12].input);
}

static void aw933xx_approch_status_check(struct aw933xx_cap *p_cap)
{
	uint32_t status0 = 0, status1 = 0;
	int32_t ch;
	uint32_t curr_status = 0;

	aw933xx_i2c_read(p_cap->i2c, REG_STAT0, &status0);
	aw933xx_i2c_read(p_cap->i2c, REG_STAT1, &status1);
	for (ch = 0; ch < AW933XX_CH_NUM_MAX; ch++) {
		if (p_cap->channels_arr[ch].input == NULL ||
				p_cap->channels_arr[ch].used == AW_FALSE) {
			AWLOGE(p_cap->dev, "channel %u not used", ch);
			continue;
		}

		curr_status = ((status0 >> ch) & 0x1) | (((status1 >> ch) & 0x1) << 1);
		if (curr_status == p_cap->channels_arr[ch].last_channel_info) {
			AWLOGE(p_cap->dev, "ch%u state not change", ch);
			continue;
		}
		switch (curr_status) {
		case 0:
			// far
			input_report_abs(p_cap->channels_arr[ch].input, ABS_DISTANCE, 0);
			AWLOGE(p_cap->dev, "ch%u far", ch);
			break;
		case 1:
			// prox0
			AWLOGE(p_cap->dev, "ch%u prox0 near", ch);
			input_report_abs(p_cap->channels_arr[ch].input, ABS_DISTANCE, 1);
			break;
		case 3:
			// prox1 & prox0
			AWLOGE(p_cap->dev, "ch%u prox1 & prox0 near", ch);
			input_report_abs(p_cap->channels_arr[ch].input, ABS_DISTANCE, 2);
			break;
		default:
			AWLOGE(p_cap->dev, "error abs distance");
			break;
		}
		input_sync(p_cap->channels_arr[ch].input);
		p_cap->channels_arr[ch].last_channel_info = curr_status;
	}
}

static void aw933xx_wear0_open_handle(struct aw933xx_cap *p_cap)
{
	int32_t ret;
	struct aw933xx_flash_data flash_data = p_cap->flash_data;

	AWLOGE(p_cap->dev, "enter");
	aw933xx_flash_read(p_cap, &flash_data);

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_OFFSET_DET_WEAR0,
							&flash_data.flash_wear0[0]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_OFFSET_REF_WEAR0,
							&flash_data.flash_wear0[1]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_RAW_DATA_DET_WEAR0,
							&flash_data.flash_wear0[2]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_RAW_DATA_REF_WEAR0,
							&flash_data.flash_wear0[3]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	AWLOGE(p_cap->dev, "wear0 %08x %08x %08x %08x", flash_data.flash_wear0[0],
			flash_data.flash_wear0[1], flash_data.flash_wear0[2],
			flash_data.flash_wear0[3]);
	aw933xx_flash_write(p_cap, &flash_data);
}

static void aw933xx_wear1_open_handle(struct aw933xx_cap *p_cap)
{
	int32_t ret;
	struct aw933xx_flash_data flash_data = p_cap->flash_data;

	AWLOGE(p_cap->dev, "enter");
	aw933xx_flash_read(p_cap, &flash_data);

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_OFFSET_DET_WEAR1,
						&flash_data.flash_wear1[0]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_OFFSET_REF_WEAR1,
							&flash_data.flash_wear1[1]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_RAW_DATA_DET_WEAR1,
							&flash_data.flash_wear1[2]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	ret = aw933xx_i2c_read(p_cap->i2c, REG_LEARN_RAW_DATA_REF_WEAR1,
							&flash_data.flash_wear1[3]);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "read REG_WEAR_STATE error");
		return;
	}

	AWLOGE(p_cap->dev, "wear1 %08x %08x %08x %08x", flash_data.flash_wear1[0],
			flash_data.flash_wear1[1], flash_data.flash_wear1[2],
			flash_data.flash_wear1[3]);

	aw933xx_flash_write(p_cap, &flash_data);
}

static void aw933xx_irq_handle_func(uint32_t irq_status, struct aw933xx_cap *p_cap)
{
	int8_t i = 0;
	uint32_t sld = 0;

	AWLOGE(p_cap->dev, "IRQSRC = 0x%08X", irq_status);

	if (((irq_status & 0x01) == 1) && (p_cap->driver_code_init_over_flag == 1)) {
		AWLOGE(p_cap->dev, "not healthy!\n");
		p_cap->fault_flag = AW933XX_UNHEALTHY;
	}

	if (irq_status & ((1 << REG_IRQSRC_CLOSEANYIRQ_BIT) |
				(1 << REG_IRQSRC_FARANYIRQ_BIT)))
		aw933xx_approch_status_check(p_cap);

	if (irq_status & (1 << REG_IRQSRC_WEARIRQ_BIT))
		aw933xx_wera_state_check(p_cap);

	for (i = REG_IRQSRC_SLD0IRQ_BIT; i <= REG_IRQSRC_SLD9IRQ_BIT; i++) {
		if ((irq_status >> i) & 0x01) {
			aw933xx_sldx_read(p_cap, i - REG_IRQSRC_SLD0IRQ_BIT, &sld);
			aw933xx_sldx_parse(p_cap, i - REG_IRQSRC_SLD0IRQ_BIT, sld);
			break;
		}
	}
	if (p_cap->dts_info.wear_open_enable) {
		if (irq_status & (1 << REG_IRQSRC_LEARNOVERWEAR0IRQ_BIT)) {
			AWLOGI(p_cap->dev, "wear0 learn irq");
			aw933xx_wear0_open_handle(p_cap);
		}

		if (irq_status & (1 << REG_IRQSRC_LEARNOVERWEAR1IRQ_BIT)) {
			AWLOGI(p_cap->dev, "wear1 learn irq");
			aw933xx_wear1_open_handle(p_cap);
		}
	}
	aw933xx_i2c_write(p_cap->i2c, REG_CMD, 0x0c);
}

static irqreturn_t aw933xx_cap_default_irq_handle(int32_t irq, void *data)
{
	struct aw933xx_cap *p_cap = (struct aw933xx_cap *)data;
	uint32_t irq_status = 0;

	// step1: read clear interrupt
	irq_status = aw933xx_rc_irqscr(p_cap->i2c);

	// step2: Read the status register for status reporting
	aw933xx_irq_handle_func(irq_status, p_cap);

	// step3: Check The chip status
	if (p_cap->fault_flag == AW933XX_UNHEALTHY) {
		AWLOGE(p_cap->dev, "found aw933xx unhealthy");
		p_cap->fault_flag = AW933XX_HEALTHY;
		disable_irq_nosync(p_cap->irq_init.to_irq);
		p_cap->irq_init.host_irq_stat = IRQ_DISABLE;
		schedule_delayed_work(&p_cap->update_work, msecs_to_jiffies(500));
	}

	return IRQ_HANDLED;
}

static int32_t aw933xx_irq_init(struct aw933xx_cap *p_cap)
{
	int32_t ret = 0;
	irq_handler_t thread_fn = p_cap->irq_cfg->thread_fn;

	snprintf(p_cap->irq_init.label, sizeof(p_cap->irq_init.label),
			 "aw933xx_%u_gpio", p_cap->dts_info.cap_num);
	snprintf(p_cap->irq_init.dev_id, sizeof(p_cap->irq_init.dev_id),
			 "aw933xx_%u_irq", p_cap->dts_info.cap_num);

	if (gpio_is_valid(p_cap->dts_info.irq_gpio)) {
		p_cap->irq_init.to_irq = gpio_to_irq(p_cap->dts_info.irq_gpio);
		ret = devm_gpio_request_one(p_cap->dev,
				p_cap->dts_info.irq_gpio,
				p_cap->irq_cfg->flags,
				p_cap->irq_init.label);
		if (ret) {
			AWLOGE(p_cap->dev,
				   "request irq gpio failed, ret = %d", ret);
			ret = -AW_ERR;
		} else {
			if (thread_fn == NULL)
				thread_fn = aw933xx_cap_default_irq_handle;
			ret = devm_request_threaded_irq(p_cap->dev,
					p_cap->irq_init.to_irq,
					p_cap->irq_cfg->handler,
					thread_fn,
					p_cap->irq_cfg->irq_flags,
					p_cap->irq_init.dev_id,
					p_cap);
			if (ret != 0) {
				AWLOGE(p_cap->dev,
					   "failed to request IRQ %d: %d",
					   p_cap->irq_init.to_irq, ret);
				ret = -AW_ERR;
			} else {
				AWLOGE(p_cap->dev,
					   "IRQ request successfully!");
				ret = AW_OK;
			}
		}
	} else {
		AWLOGE(p_cap->dev, "irq gpio invalid!");
		return -AW_ERR;
	}

	AWLOGE(p_cap->dev, "disable_irq");
	p_cap->irq_init.host_irq_stat = IRQ_DISABLE;
	disable_irq(p_cap->irq_init.to_irq);

	AWLOGE(p_cap->dev, "irq init success!");

	return AW_OK;
}

static void aw933xx_node_free(struct aw933xx_cap *p_cap)
{
	sysfs_remove_group(&p_cap->i2c->dev.kobj, &aw933xx_attribute_group);
}

static int32_t aw933xx_init_platform_resources(struct aw933xx_cap *p_cap)
{
	uint32_t ret = -AW_ERR;

	// internal pull-up
	if (p_cap->dts_info.use_inter_pull_up == true) {
		ret = aw933xx_pinctrl_init(p_cap);
		if (ret < 0) {
			AWLOGE(p_cap->dev, "error init pin ctrl failed");
			return ret;
		}
		aw933xx_set_pin_out_level(p_cap, 1);
	}

	ret = aw933xx_create_node(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "create node error!");
		goto err_sysfs_nodes;
	}

	// step 3.Initialization interrupt
	ret = aw933xx_irq_init(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "interrupt initialization error!");
		goto err_irq_init;
	}

	// step 4. init input
	ret = aw933xx_input_init(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "input_init error!");
		goto err_input_init;
	}

	return AW_OK;

err_input_init:
	aw933xx_irq_free(p_cap);

err_irq_init:
	aw933xx_node_free(p_cap);

err_sysfs_nodes:
	if (p_cap->dts_info.use_inter_pull_up == true)
		aw933xx_pinctrl_deinit(p_cap);

	return -AW_ERR;
}

static uint32_t aw933xx_chip_init(struct aw933xx_cap *p_cap)
{
	int32_t ret = 0;
	uint32_t val = 0;

	// 1. check chip id
	ret = aw933xx_check_chipid(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "check chip id failed");
		return -AW_ERR;
	}

	// 2. sw reset
	aw933xx_soft_reset(p_cap);

	// 3. check init over
	ret = aw933xx_read_init_over_irq(p_cap);
	if (ret != AW_OK) {
		ret = aw933xx_i2c_read(p_cap->i2c, 0xF800, &val);
		if (ret != AW_OK) {
			AWLOGE(p_cap->dev, "read init over irq error");
			return ret;
		}
		AWLOGE(p_cap->dev, "0xF800=0x%04X", val);
		if ((val >> 16) == 0) {
			AWLOGE(p_cap->dev, "check 0xF800 error");
			return ret;
		}
	}
	// 4. update coderam and reg config
	aw933xx_update_delay(p_cap);

	return AW_OK;
}

static int32_t aw933xx_init(struct aw933xx_cap *p_cap)
{
	uint32_t ret = -AW_ERR;

	// 1. parse dts
	ret = aw933xx_parse_dts(p_cap->dev, p_cap->i2c->dev.of_node, &p_cap->dts_info);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "parse dts error!");
		return ret;
	}

	// 2. init other var
	aw933xx_init_other_val(p_cap);

	// 3. init platform resource
	ret = aw933xx_init_platform_resources(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "init platform resourses failed");
		return ret;
	}

	// 4. init chip
	ret = aw933xx_chip_init(p_cap);
	if (ret != AW_OK) {
		aw933xx_irq_free(p_cap);
		aw933xx_node_free(p_cap);
		if (p_cap->dts_info.use_inter_pull_up == true)
			aw933xx_pinctrl_deinit(p_cap);
		mutex_destroy(&aw933xx_lock);
		return -AW_ERR;
	}

	return AW_OK;
}
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 30))
static int32_t aw933xx_i2c_probe(struct i2c_client *i2c )
#else
static int32_t aw933xx_i2c_probe(struct i2c_client *i2c, const struct i2c_device_id *id)
#endif
{
	int32_t ret = 0;
	struct aw933xx_cap *p_cap = NULL;

	pr_info("aw933xx probe entry");
	// 1. check i2c function
	if (!i2c_check_functionality(i2c->adapter, I2C_FUNC_I2C)) {
		pr_err("check_functionality failed!\n");
		return -EIO;
	}

	// 2. apply memory
	p_cap = devm_kzalloc(&i2c->dev, sizeof(struct aw933xx_cap), GFP_KERNEL);
	if (p_cap == NULL) {
		ret = -ENOMEM;
		return ret;
	}

	// 3. set client data
	p_cap->dev = &i2c->dev;
	p_cap->i2c = i2c;
	i2c_set_clientdata(i2c, p_cap);

	// 4. check regulator power
	ret = aw933xx_regulator_power(p_cap);
	if (ret != AW_OK) {
		AWLOGE(p_cap->dev, "regulator_power error!");
		return ret;
	}

	// 5. init driver
	ret = aw933xx_init(p_cap);
	if (ret != AW_OK) {
		aw933xx_power_deinit(p_cap);
		AWLOGE(p_cap->dev, "aw93xx init error!");
		return ret;
	}

	return 0;
}

static int aw933xx_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct aw933xx_cap *p_cap = i2c_get_clientdata(client);

	AWLOGE(dev, "enter");
	if (p_cap->dts_info.use_pm == true)
		aw933xx_mode_set(p_cap, p_cap->pm_info->suspend_set_mode);

	return 0;
}

static int aw933xx_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct aw933xx_cap *p_cap = i2c_get_clientdata(client);

	AWLOGE(dev, "enter");
	if (p_cap->dts_info.use_pm == true)
		aw933xx_mode_set(p_cap, p_cap->pm_info->resume_set_mode);

	return 0;
}

static void aw933xx_i2c_shutdowm(struct i2c_client *i2c)
{
	struct aw933xx_cap *p_cap = i2c_get_clientdata(i2c);

	aw933xx_mode_set(p_cap, p_cap->pm_info->shutdown_set_mode);
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 1, 0))
static void aw933xx_i2c_remove(struct i2c_client *i2c)
#else
static int32_t aw933xx_i2c_remove(struct i2c_client *i2c)
#endif
{

	struct aw933xx_cap *p_cap = i2c_get_clientdata(i2c);

	// remove node
	sysfs_remove_group(&(p_cap->i2c->dev.kobj), &aw933xx_attribute_group);

	// deint pin
	if (p_cap->dts_info.use_inter_pull_up == true)
		aw933xx_pinctrl_deinit(p_cap);

	// deint power
	if (p_cap->dts_info.use_regulator_flag == true)
		aw933xx_power_deinit(p_cap);

	AWLOGE(p_cap->dev, "%s ok!", __func__);

#if (LINUX_VERSION_CODE < KERNEL_VERSION(6, 1, 0))
	return 0;
#endif
}

const struct of_device_id aw933xx_dt_match[] = {
	{
		.compatible = "awinic,aw933xx_cap",
	},
	{},
};

static const struct i2c_device_id aw933xx_i2c_id[] = {
	{AW933XX_I2C_NAME, 0},
	{},
};

static const struct dev_pm_ops g_aw933xx_pm_ops = {
	.suspend = aw933xx_suspend,
	.resume = aw933xx_resume,
};

MODULE_DEVICE_TABLE(i2c, aw933xx_i2c_id);

static struct i2c_driver aw933xx_i2c_driver = {
	.driver = {
		.name = AW933XX_I2C_NAME,
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(aw933xx_dt_match),
		.pm = &g_aw933xx_pm_ops,
	},
	.probe = aw933xx_i2c_probe,
	.remove = aw933xx_i2c_remove,
	.shutdown = aw933xx_i2c_shutdowm,
	.id_table = aw933xx_i2c_id,
};

static int32_t __init aw933xx_i2c_init(void)
{
	int32_t ret = 0;

	pr_info("aw933xx driver version %s\n", AW933XX_DRIVER_VERSION);

	ret = i2c_add_driver(&aw933xx_i2c_driver);
	if (ret) {
		pr_err("fail to add aw933xx device into i2c\n");
		return ret;
	}

	return 0;
}

module_init(aw933xx_i2c_init);

static void __exit aw933xx_i2c_exit(void)
{
	i2c_del_driver(&aw933xx_i2c_driver);
}
module_exit(aw933xx_i2c_exit);
MODULE_DESCRIPTION("AWINIC AW933XX Driver");

MODULE_LICENSE("GPL v2");
