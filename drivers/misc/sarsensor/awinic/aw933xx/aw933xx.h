/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __AW933XX_H__
#define __AW933XX_H__
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/of_gpio.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/slab.h>
#include <linux/version.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/debugfs.h>
#include <linux/uaccess.h>
#include <linux/syscalls.h>
#include <linux/string.h>
#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/types.h>
#include <linux/kern_levels.h>
#include <linux/regulator/consumer.h>
#include <linux/power_supply.h>
#include <linux/decompress/mm.h>
#include <linux/pinctrl/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/fs.h>    
#include <linux/fcntl.h> 

enum aw933xx_cs_2_irq {
	AW933XX_CS2_IRQ = 2,
	AW933XX_CS5_IRQ = 5,
};

#define AW933XX_CSX_TO_IRQ			(AW933XX_CS2_IRQ)

/* It is determined by the specific number of channels of the chip. */
/* eg: 12/7/5/3 */
#define AW933XX_CH_NUM_MAX			(12)

#ifndef AW_TRUE
#define AW_TRUE					(1)
#endif

#ifndef AW_FALSE
#define AW_FALSE				(0)
#endif

#ifndef OFFSET_BIT_0
#define OFFSET_BIT_0				(0)
#endif

#ifndef OFFSET_BIT_8
#define OFFSET_BIT_8				(8)
#endif

#ifndef OFFSET_BIT_16
#define OFFSET_BIT_16				(16)
#endif

#ifndef OFFSET_BIT_24
#define OFFSET_BIT_24				(24)
#endif

#ifndef WORD_LEN
#define WORD_LEN				(4)
#endif

#ifndef GET_BITS_7_0
#define GET_BITS_7_0				(0x00FF)
#endif

#ifndef GET_BITS_15_8
#define GET_BITS_15_8				(0xFF00)
#endif

#ifndef GET_BITS_24_16
#define GET_BITS_24_16				(0x00FF0000)
#endif

#ifndef GET_BITS_31_25
#define GET_BITS_31_25				(0xFF000000)
#endif

#define HALF_WORD				(0xf)
#define ONE_WORD				(0xff)

#define AWLOGD(dev, format, arg...) \
		 dev_dbg(dev, \
			"[%s:%d] "format"\n", __func__, __LINE__, ##arg)

#define AWLOGI(dev, format, arg...) \
		dev_info(dev, \
			"[%s:%d] "format"\n", __func__, __LINE__, ##arg)

#define AWLOGE(dev, format, arg...) \
		 dev_err(dev, \
			"[%s:%d] "format"\n", __func__, __LINE__, ##arg)

#define AW933XX_SRAM_START_ADDR_1				(0x2000)
#define AW933XX_SRAM_END_ADDR_1					(0x4ff4 + 4)
#define AW933XX_SRAM_START_ADDR_2				(0x1400)
#define AW933XX_SRAM_END_ADDR_2					(0x1f8f)

#define AW933XX_VCC_MIN_UV						(1700000)
#define AW933XX_VCC_MAX_UV						(3600000)
#define AW933XX_I2C_TRANS_ONE_PACK_SIZE			(32)
//#define AW933XX_SRAM_UPDATE_ONE_PACK_SIZE		(1024)
#define AW933XX_SRAM_UPDATE_ONE_PACK_SIZE		(32)
#define AW933XX_SRAM_UPDATE_ONE_UINT_SIZE		(4)
#define AW933XX_SRAM_START_ADDR					(0x2000)
#define AW933XX_SRAM_END_ADDR					(0x4ff4 + 4)
#define AW933XX_SRAM_SIZE						(AW933XX_SRAM_END_ADDR - AW933XX_SRAM_START_ADDR)
#define AW933XX_SRAM_DEFAULT_VAL				(0xffffffff)

/* No modify */
#define AW933XX_MAX_SLD_NUMS_PLUS_WEAR		(13)

#define AW933XX_I2C_RETRIES			(3)
#define AW933XX_REG_DATA_LEN		(4)
#define AW933XX_REG_ADDR_LEN		(2)
#define AW933XX_CPU_OSC_CTRL_MASK	(1)
#define AW933XX_OFFSET_LEN			(15)

#define AW933XX_DATA_OffSET_2		(2)
#define AW933XX_DATA_OffSET_3		(3)
#define AW933XX_AWRW_OffSET			(20)
#define AW933XX_AWRW_DATA_WIDTH		(5)
#define AW933XX_RST_DELAY_MS		(30)
#define AW933XX_AOT_DELAY_MS		(500)

#define AW933XX_DATA_PROCESS_FACTOR						(1024)
#define AW933XX_STEP_LEN_UNSIGNED_CAP_ROUGH_ADJ			(9900)
#define AW933XX_STEP_LEN_UNSIGNED_CAP_FINE_ADJ			(152)
#define AW933XX_STEP_LEN_UNSIGNED_CAP_ENLARGE			(10000)
#define AW933XX_SRAM_UPDATE_ONE_UINT_SIZE				(4)
#define AW933XX_POWER_ON_SYSFS_DELAY_MS					(5000)
#define AW933XX_GET_OFFSET_DELAY_MS					(500)
#define AW93303_NAME	("aw93303")
#define AW93305_NAME	("aw93305")
#define AW93307_NAME	("aw93307")
#define AW93310_NAME	("aw93310")
#define AW93312_NAME	("aw93312")
#define AWS93312PLR_NAME	("aws93312")

#define AW933XX_DIFF_PROX_MIN					(0)
#define AW933XX_DIFF_PROX_MAX					(1000000)

#define AW933XX_GPIO_DIRIN_EN				(0xFFF)
#define AW933XX_GPIO_PU_EN					(0xFFF)
#define AW933XX_GPIO_PU_DIS					(0)
#define AW933XX_GPIO_PD_EN					(0xFFF)
#define AW933XX_GPIO_PD_DIS					(0)

enum AW933XX_IRQSRC {
	REG_IRQSRC_INITOVERIRQ_BIT,
	REG_IRQSRC_CLOSEANYIRQ_BIT,
	REG_IRQSRC_FARANYIRQ_BIT,
	REG_IRQSRC_AOTDONEIRQ_BIT,
	REG_IRQSRC_CONVOVERIRQ_BIT,
	REG_IRQSRC_SLD0IRQ_BIT,
	REG_IRQSRC_SLD1IRQ_BIT,
	REG_IRQSRC_SLD2IRQ_BIT,
	REG_IRQSRC_SLD3IRQ_BIT,
	REG_IRQSRC_SLD4IRQ_BIT,
	REG_IRQSRC_SLD5IRQ_BIT,
	REG_IRQSRC_SLD6IRQ_BIT,
	REG_IRQSRC_SLD7IRQ_BIT,
	REG_IRQSRC_SLD8IRQ_BIT,
	REG_IRQSRC_SLD9IRQ_BIT,
	REG_IRQSRC_WEARIRQ_BIT,
	REG_IRQSRC_WDTIRQ_BIT,
	REG_IRQSRC_LEARNOVERWEAR0IRQ_BIT,
	REG_IRQSRC_LEARNOVERWEAR1IRQ_BIT,
	REG_IRQSRC_TOUCHCLOSEFARANYIRQ_BIT,
};


#define AW_CAP_FLIP_U16(value) ((((value) & (0x00FF)) << (8)) | (((value) & (0xFF00)) >> (8)))
#define AW_CAP_FLIP_U32(value) ((((value) & (0x000000FF)) << (24)) | ((((value) & (0x0000FF00))) << (8)) | (((value) & (0x00FF0000)) >> (8)) | (((value) & (0xFF000000)) >> (24)))

enum aw933xx_state {
	AW_OK,
	AW_ERR,
	AW_PARA_ERR,
	AW_VERS_ERR,
	AW_ERR_CHIPID,
	AW_ERR_IRQ_INIT_OVER,
	AW_PROT_UPDATE_ERR,
	AW_REG_LOAD_ERR,
	AW_INVALID_PARA,
	AW_BIN_PARA_INVALID,
	AW_FW_CHECK_ERR,
	AW_BT_CHECK_ERR,
	AW_OTEHR_CHECK_ERR,
	AW_BIN_NAME_CHECK_ERR,
};

enum aw933xx_host_irq_state {
	IRQ_ENABLE,
	IRQ_DISABLE,
};

enum aw933xx_health_check {
	AW933XX_HEALTHY = 0,
	AW933XX_UNHEALTHY = 1,
};

enum aw933xx_i2c_flag {
	AW933XX_I2C_WR,
	AW933XX_I2C_RD,
	AW933XX_PACKAGE_RD,
};

enum aw933xx_chip_id {
	AW93303_CHIP_ID = 0xA9630340,
	AW93303BFOR_CHIP_ID = 0xA9630300,
	AW93305_CHIP_ID = 0xA9630520,
	AW93305BFOR_CHIP_ID = 0xA9630500,
	AW93307_CHIP_ID = 0xA9330710,
	AW93310_CHIP_ID = 0xA9331010,
	AW93312_CHIP_ID = 0xA9331210,
	AWS93312PLR_CHIP_ID = 0xA93312A0,
};


// aw933xx operation mode
enum aw933xx_op_mode {
	AW933XX_ACTIVE_MODE = 0x01,
	AW933XX_SLEEP_MODE = 0x02,
	AW933XX_DEEPSLEEP_MODE = 0x03,
	AW933XX_WEAR_AUTO_LEARN_MODE = 0xA,
};

enum aw933xx_ram_mode {
	AW933XX_RAM_UPDATE = 1,
	AW933XX_RAM_CHECK
};

enum aw933xx_cap_mode {
	AW933XX_UNSIGNED_CAP = 0,
	AW933XX_SIGNED_CAP = 4,
	AW933XX_MUTUAL_CAP = 5,
};

enum aw933xx_bit {
	AW_BIT0,
	AW_BIT1,
	AW_BIT2,
	AW_BIT3,
	AW_BIT7 = 7,
	AW_BIT8 = 8,
	AW_BIT16 = 16,
	AW_BIT24 = 24,
	AW_BIT28 = 28,
	AW_BIT32 = 32,
};

struct aw933xx_dts_info {
	uint32_t cap_num;
	int32_t irq_gpio;
	uint32_t channel_use_flag;
	bool use_regulator_flag;
	bool use_inter_pull_up;
	bool use_pm;
	bool wear_open_enable;
};

struct aw933xx_pm_info {
	enum aw933xx_op_mode suspend_set_mode;
	enum aw933xx_op_mode resume_set_mode;
	enum aw933xx_op_mode shutdown_set_mode;
};

struct aw933xx_reg_data {
	unsigned char rw;
	unsigned short reg;
};

struct aw933xx_diff {
	uint16_t diff0_reg;
	uint16_t diff_step;
	//Data format:S21.10, Floating point types generally need to be removed
	uint32_t rm_float;
};

struct aw933xx_chip_mode_info {
	uint32_t init_mode;		// chip init over set mode
	uint32_t active;		// chip active mode
	uint32_t pre_init_mode; // chip mode when power on
};

struct aw933xx_bin_info {
	const uint8_t *bin_name;
	uint32_t bin_data_ver;
};


struct aw933xx_reg_list {
	uint8_t reg_none_access;
	uint8_t reg_rd_access;
	uint8_t reg_wd_access;
	const struct aw933xx_reg_data *reg_perm;
	uint32_t reg_num;
};

struct aw933xx_pinctrl {
	struct pinctrl *pinctrl;
	struct pinctrl_state *default_sta;
	struct pinctrl_state *int_out_high;
	struct pinctrl_state *int_out_low;
};

struct aw933xx_awrw_info {
	uint8_t rw_flag;
	uint8_t addr_len;
	uint8_t data_len;
	uint8_t reg_num;
	uint32_t i2c_tranfar_data_len;
	uint8_t *p_i2c_tranfar_data;
};

struct aw933xx_irq_init {
	int32_t to_irq;
	uint8_t host_irq_stat;
	void *data;
	uint8_t label[30];
	uint8_t dev_id[30];
};

struct aw933xx_para_info {
	const uint32_t *reg_arr;
	uint32_t reg_arr_len;
};

struct aw933xx_channels_info {
	uint16_t used;
	uint32_t last_channel_info;
	struct input_dev *input;
	uint8_t name[20];
};



struct aw933xx_irq_cfg {
	unsigned long flags;
	unsigned long irq_flags;
	irq_handler_t handler;
	irq_handler_t thread_fn;

};

#define AW933XX_SLDX_STEP					(0x5C)

#define AW933XX_PRESS_STAT_IDX					(0)
#define AW933XX_PRESS_VALID_DAT					(0x0f)
#define AW933XX_CLICK_STAT_IDX					(4)
#define AW933XX_CLICK_VALID_DAT					(0x3f)
#define AW933XX_SLIDE_STAT_IDX					(10)
#define AW933XX_SLIDE_VALID_DAT					(0x3f)
#define AW933XX_BTN_POS_X_IDX					(16)
#define AW933XX_BTN_POS_Y_IDX					(24)
#define AW933XX_BTN_POS_MASK					(0xFF)

#define AW933XX_SLIDE_WEAR_STATE_MASK				(0x3)

#define AW933XX_EVENT_SLIDE_DIR_UP				(1)
#define AW933XX_EVENT_SLIDE_DIR_DOWN				(2)
#define AW933XX_EVENT_SLIDE_DIR_LEFT				(4)
#define AW933XX_EVENT_SLIDE_DIR_RIGHT				(8)

#define AW933XX_EVENT_PRESS					(1)
#define AW933XX_EVENT_PRESS_LONG				(3)
#define AW933XX_EVENT_PRESS_SUPER_LONG				(7)

struct aw933xx_event {
	uint8_t click;
	uint8_t press;
	uint8_t long_press;
	uint8_t super_long_press;
	uint8_t wear;
	uint8_t right_wareds;
	uint8_t left_wareds;
	uint8_t up_wareds;
	uint8_t down_wareds;
	uint8_t in_ear;
	uint8_t btn_pos_y;
	uint8_t btn_pos_x;
};

struct aw933xx_flash_data {
	uint32_t flash_wear0[4];
	uint32_t flash_wear1[4];
};

struct aw933xx_cap {
	uint32_t chip_id;
	uint8_t chip_name[20];
	uint8_t reg_name[50];
	uint8_t fault_flag;
	bool driver_code_init_over_flag;
	bool reg_bin_load_flag;
	bool code_ram_bin_load_flag;
	bool power_enable;
	enum aw933xx_op_mode last_mode;

	struct i2c_client *i2c;
	struct device *dev;
	struct regulator *vcc;
	struct aw933xx_dts_info dts_info;
	struct aw933xx_irq_init irq_init;
	struct aw933xx_pinctrl pinctrl;
	const struct aw933xx_pm_info *pm_info;
	const struct aw933xx_chip_mode_info *chip_mode_info;
	const struct aw933xx_reg_list *p_reg_list;
	const struct aw933xx_diff *p_diff;
	struct aw933xx_bin_info *code_ram_info;
	struct aw933xx_bin_info *reg_bin_info;
	struct aw933xx_irq_cfg *irq_cfg;
	// struct aw933xx_irq_init irq_init;
	struct aw933xx_channels_info *channels_arr;
	// struct aw_channels_info slider;
	const struct aw933xx_para_info *para_info;
	struct delayed_work get_offset_work;
	struct delayed_work update_work;
	struct aw933xx_awrw_info awrw_info;
	struct aw933xx_flash_data flash_data;

	struct aw933xx_event event;
};

#endif
