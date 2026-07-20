/*
 *-----------------------------------------------------------------------------
 * The confidential and proprietary information contained in this file may
 * only be used by a person authorised under and to the extent permitted
 * by a subsisting licensing agreement from  CHIPSEA.
 *
 *            (C) COPYRIGHT 2020 SHENZHEN CHIPSEA TECHNOLOGIES CO.,LTD.
 *                ALL RIGHTS RESERVED
 *
 * This entire notice must be reproduced on all copies of this file
 * and copies of this file may only be made by a person if such person is
 * permitted to do so under the terms of a subsisting license agreement
 * from CHIPSEA.
 *
 *      Release Information : CSA37F71 chip forcetouch fw driver head file
 *      version : v1.x
 *-----------------------------------------------------------------------------
 */

#ifndef _CS_PRESS_H_
#define _CS_PRESS_H_

#define CS_I2C_ADDR        0x50 /* (0xA0>>1) */

#include <linux/device.h>
#include <linux/init.h>
#include <linux/string.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/timer.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/gpio.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/miscdevice.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_gpio.h>
#include <linux/pm.h>
#include <linux/firmware.h>
#include <linux/netdevice.h>
#include <linux/mount.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/gpio.h>
#include <linux/io.h>
#include <linux/of_gpio.h>
#include <linux/of_device.h>
#include <linux/of_address.h>
#include <linux/interrupt.h>
#include <linux/of_irq.h>
#include <linux/completion.h>
#include <linux/kthread.h>
#include <linux/unistd.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/pinctrl/consumer.h>

#include <linux/types.h>

// 等待队列相关
#include <linux/wait.h>
// poll相关 - 4.1.15内核没有__poll_t，使用unsigned int
#include <linux/poll.h>

#ifdef CONFIG_MTK_I2C_EXTENSION
#include <linux/dma-mapping.h>
#endif

#define FW_FILE_NAME            "cs_press.nfw"
#define BOOT_TYPE_V             0x72

/*
 *@ LOG format
 */
#define LOG_ERR(fmt, args...)       pr_err("[cs_press][ERR] [%s: %d] "fmt, \
                                           __func__, __LINE__, ##args)
#define LOG_INFO(fmt, args...)      pr_err("[cs_press][INFO] [%s: %d] "fmt, \
                                           __func__, __LINE__, ##args)
#define LOG_DEBUG(fmt, args...)     pr_err("[cs_press][DEBUG] [%s: %d] "fmt, \
                                           __func__, __LINE__, ##args)

#define RSTPIN_RESET_ENABLE             1
#define CS_PRESS_CNT                    1

#define RETRY_NUM                       5
#define READ_TIMEOUT                    1000
#define DEBUG_MODE_DELAY_TIME           20
#define CS_MANUFACTURER_ID_LENGTH       2
#define CS_MODULE_ID_LENGTH             2
#define CS_FW_VERSION_LENGTH            4/*6*/
#define CS_CALI_PARA_LENGTH             8
#define RST_GPIO_HIGH                   1
#define RST_GPIO_LOW                    0
#define POWER_GPIO_HIGH                 1
#define POWER_GPIO_LOW                  0
#define IIC_KEY_EVENT                   0xD3
#define CS_FORCE_TRIG_LENGTH            6
#define CS_SCANT_PERIOD_LENGTH          4
#define CS_WORK_MODE_LENGTH             3
#define CS_SHELL_TEMP_LENGTH            4

#define ON_DETECTION        0       /* 模组连通 */
#define OFF_DETECTION       1       /* 模组断开 */

#define AP_VERISON_NUM                  4       /* 固件版本字节数 */
#define AP_DAC_TO_UV_NUM                2       /* 固件DAC_TO_UV字节数 */
#define AP_ADC_TO_UV_NUM                3       /* 固件ADC_TO_UV字节数 */
#define AP_TEMPERATURE_FACTOR_NUM       12      /* 固件温度系数字节数 */
#define ALGORITHM_PARAMETER_BYTE_NUM    12      /* 固件阈值参数字节数 */
#define AP_CPUID_BYTE_NUM               4       /* 固件CPUID字节数 */
#define AP_PDID_BYTE_NUM                4       /* 固件PDID字节数 */
#define AP_CHIP_MODEL_BYTE_NUM          8       /* 固件芯片型号字节数 */
#define AP_RST_REGISTER_BYTE_NUM        4       /* 固件复位源寄存器字节数 */
#define AP_DOME_PARAMETER_BYTE_NUM      16      /* 固件dome参数字节数 */
#define AP_PERIOD_CNT_BYTE_NUM          8       /* 固件周期计数字节数 */
#define AP_CAL_TEMPLATE_BYTE_NUM        174//246     /* 固件校准模版字节数 */
#define AP_CAL_TEMPLATE_DATA_NO         0//1       /* 固件校准模版读取数据包号 */

#define AP_CALIBRATION_FACTOR_REG       0x24    /* 固件校准系数寄存器地址 */
#define AP_DAC_TO_UV_FACTOR_REG         0x1C    /* 固件dac_uv系数寄存器地址 */
#define AP_SENSOR_OFFSET_REG            0x17    /* 固件offset寄存器地址 */
#define AP_ADC_TO_UV_FACTOR_REG         0x1B    /* 固件adc_uv系数寄存器地址 */
#define AP_TEMPERATURE_FACTOR_REG       0x25    /* 固件温度系数寄存器地址 */
#define AP_COMMAND_REG                  0x02    /* 固件指令寄存器地址 */
#define AP_STATIC_EVENT_REG             0x20    /* 固件静态中断事件寄存器地址 */
#define AP_KEY_MODE_REG                 0x55    /* 固件运行模式寄存器 */
#define AP_PERIOD_MODE_REG              0x56    /* 固件周期寄存器 */
#define AP_ALGORITHM_PARAMETER_CONFIG_REG   0x5E/* 固件阈值参数寄存器 */
#define AP_CPUID_PDID_REG               0x0B    /* 固件ID号寄存器 */
#define AP_CHIP_MODEL_REG               0x0D    /* 固件芯片型号寄存器 */
#define AP_PHONE_PPSTURE_REG            0xB9    /* 固件手机姿态寄存器 */
#define AP_DOME_KEY_REG                 0xC2    /* 固件dome按键配置寄存器 */
#define AP_DOME_READ_REG                0xC3    /* 固件dome按键读取寄存器 */
#define AP_MACHINE_TEMPERATUREE_REG     0x54    /* 固件机器温度寄存器 */
#define AP_INT_DEBUG_MODE_REG           0xBE    /* 固件INT DEBUG寄存器 */
#define AP_EVENT_READ_MODE_REG          0xBF    /* 固件配置0x24接口模式寄存器 */
#define AP_EVENT_READ_READY_REG         0xC4    /* 固件读取0x20接口ready寄存器 */
#define AP_MACHINE_TYPE_REG             0xC5    /* 固件机器模式寄存器 */
#define AP_PERIOD_CNT_REG               0xC6    /* 固件周期计数寄存器 */
#define AP_CALBRATION_READ_REG          0x29    /* 固件校准系数读取寄存器 */
#define AP_CAP_CALIBRATION_FACTOR_REG   0xC1    /* 固件电容校准系数寄存器地址 */
#define AP_CAP_EDGE_CALIBRATION_DATA_REG   0xC0 /* 固件电容边缘校准坐标寄存器地址 */

typedef enum {
   E_STATE_DRIVER_START,
   E_STATE_DRIVER_LOOP,
} driver_state_e;

typedef struct {
    short temperature;                  /* 温度*10 */
    short temperature_adc;              /* 温度ADC */
    short temperature_ctk[2];           /* 温度系数ctk*1000 */
    short temperature_ctb[2];           /* 温度系数ctb*1000 */
} CS_STATIC_TEMPERATURE;

#define CS_PRESS_DEV_ADDR_M             0xE4
#define CS_PRESS_DEV_ADDR_F             0xA0
#define CS_PRESS_DEV_ADDR_HID           0x2A

#define CH_NUM                         (4)

#define BOOT_FW_WRITE_CMD {0xaa, 0x55, 0xa5, 0x5a}
#define BOOT_FW_JUMP_CMD  {0xA6, 0x00, 0x00, 0x5A}
#define BOOT_FW_WFLAG_CMD {0x50, 0x41, 0x53, 0x73}
/* reg addr */
/* ndt reg */
#define AP_RW_TEST_REG                  0x00 /* R/W read write test len = 10 */
#define AP_VERSION_REG                  0x10 /* R firmware infomation len = 6 */
#define AP_RD_CAIL_REG                  0x24 /* R len = 8 */
#define AP_RD_SONSOR_SATUS_REG          0x29 /* R len = 2 */
#define AP_RD_GPIO_STATUS_REG           0x2E /* R gpio status len = 6 */

#define AP_RD_TP_INFO_REG               0x52

#define AP_RD_APPLICATION_SATUS_REG     0x55 /* R application status len = 1 */
/* R/W button force triggering/releasing threshold value len = 8 */
#define AP_RW_BUTTON_FORCE_RELEASE_THR_REG      0x5B
#define AP_RW_BUTTON_FORCE_THR_REG      0x5D /* R/W button force triggeringthreshold value len=6 */
#define AP_RW_SCANT_PERIOD_REG          0x5E /* R/W scant period value len = 4 */
#define AP_RW_WORK_MODE_REG             0x5F /* R/W work mode len = 4 */
#define AP_RW_SHEll_TEMP_REG            0x61 /* R/W shell temp len = 4 */

#define AP_W_GPIO_TEST_REG              0x30 /* W io test len = 2 */

#define DEBUG_CLEAR_MODE                0x00
#define DEBUG_RAW_MODE                  0x10 /* rawdata */
#define DEBUG_FORCE_DATA_MODE           0x20 /* forcedata */
#define DEBUG_WRITE_COEF                0x30
#define DEBUG_READ_COEF                 0x31
#define DEBUG_WRITE_THRESHOLD           0x32
#define DEBUG_READ_THRESHOLD            0x33

#define DEBUG_MODE_REG                  0xFB
#define DEBUG_READY_REG                 0xFC
#define DEBUG_DATA_REG                  0xFD

#define AP_RESET_MCU_REG                0x01
#define AP_DEVICE_ID_REG                0x02
#define AP_MANUFACTURER_ID_REG          0x03
#define AP_MODULE_ID_REG                0x04

#define AP_WAKEUP_REG                   0x06
#define AP_SLEEP_REG                    0x07
#define AP_CALIBRATION_REG              0x1c
#define AP_WATCH_MODE_REG               0x1d

#define AP_FORCEDATA_REG                0x20

#define BOOT_CMD_REG                    0x0000
#define BOOT_RESET_REG                  0xF17C
#define BOOT_RESET_REG_HID              0x2010

/* updata info */
#define FW_ADDR_CODE_LENGTH             0x0e
#define FW_ADDR_VERSION                 0x08/*0x0A*/
#define FW_ADDR_CODE_START              0x100
#define FW_ONE_BLOCK_LENGTH_W           128
#define FW_ONE_BLOCK_LENGTH_R           256
#define BOOT_CMD_LENGTH                 4
#define FW_UPDATA_MAX_LEN              (64*1024)

/* mode config */
#define AP_W_CAL_FACTOR_DEBUG_MODE      0x30
#define AP_R_CAL_FACTOR_DEBUG_MODE      0x31

#define AP_W_PRESS_LEVEL_DEBUG_MODE     0x32
#define AP_R_PRESS_LEVEL_DEBUG_MODE     0x33

#define AP_CALIBRATION_DEBUG_MODE       0x34
#define AP_R_SENSOR_STATUS_DEBUG_MODE   0x36
#define AP_R_OFFSET_DEBUG_MODE          0x37

#define AP_R_RAWDATA_DEBUG_MODE         0x01

#define AP_R_NOISE_DEBUG_MODE           0x11
#define AP_R_PROCESSED_DEBUG_MODE       0x14
#define AP_R_NDT_DEBUG_MODE             0xF8

/* linux driver info */
#define CS_PRESS_NAME                   "cs_press"
#define MISC_DEVICE_NAME                "ndt"
#define MISC_EVENT_DEVICE_NAME          "ndt_event"
#define CS_SYSFS_NAME                   "cs_press"

#define SHELL_TEMP_DELAY_TIME           (2000)
#define CHECK_DELAY_TIME                (20000)
#define I2C_CHECK_SCHEDULE

//#define INT_SET_EN 
 //#define INPUT_SET_EN

#define CALIBRATION_SUCCESS_FALG        0xf0
#define CALIBRATION_FAIL_FALG           0xf2
#define CALIBRATION_OVERTIME_FALG       0xff

#define AFE_MAX_CH                      8
#define AFE_USE_CH                      2       /* 传感器通道数 */
#define CAP_USE_CH                      6       /* 电容通道数 */
#define STATIC_EVENT_BYTE_NUM           100     /* 读取静态中断事件的字节数 */
#define KEY_NUM                         1

#define HIGH_VER_FILE_UPDATE            0
#define FORCE_FILE_UPDATE               1

#define PRESS_GEAR_LEVEL_LOW            1
#define PRESS_GEAR_LEVEL_MID            2
#define PRESS_GEAR_LEVEL_HIGH           3

#define  SCENE_NUM                      10
#define  PRESS_NUM                      10

#define  NAME_MAX_LENS                  256
#ifndef MIN
#define MIN(A, B) ((A) < (B) ? (A) : (B))
#endif

#define DEFAULT_RUN_DELAY_TIME          50

/* event data */

struct cs_press_event_data {
    uint16_t action; /* 按下、抬起、长按 */
    uint16_t area;  /* 区域（保留字段） */
    uint16_t level; /* 触摸、轻按、重按、长触摸、轻长按、重长按 */
    uint64_t timestamp;
    struct list_head list;
};

#define EVENT_BUFFER_COUNT      10

struct cs_press_event_dev_t {
    bool is_initialized; // 是否初始化
    wait_queue_head_t wait;
    spinlock_t event_lock;
    struct list_head event_list;
    uint32_t event_count;
};

struct cs_press_t {
    int major;
    struct device *device_irq;
    struct i2c_client *client;
    struct kobject *kobj;

    /* GPIO pin */
    int rst_gpio;
    int power_gpio;

    struct proc_dir_entry *p_proc_dir;

    unsigned short read_reg_len;
    unsigned char read_reg_data[64];

    unsigned char update_type;
    unsigned char updating_flag;


#ifdef I2C_CHECK_SCHEDULE
    struct delayed_work i2c_check_worker;
#endif
    struct delayed_work update_worker;

    struct delayed_work delay_run_worker;
};

#endif
