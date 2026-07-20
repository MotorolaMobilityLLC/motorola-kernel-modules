/*
 *-----------------------------------------------------------------------------
 * The confidential and proprietary information contained in this file may
 * only be used by a person authorised under and to the extent permitted
 * by a subsisting licensing agreement from  CHIPSEA.
 *
 *              (C) COPYRIGHT 2020 SHENZHEN CHIPSEA TECHNOLOG_ERRIES CO.,LTD.
 *                  ALL RIGHTS RESERVED
 *
 * This entire notice must be reproduced on all copies of this file
 * and copies of this file may only be made by a person if such person is
 * permitted to do so under the terms of a subsisting license agreement
 * from CHIPSEA.
 *
 *        Release Information : cs_press chip forcetouch fw linux driver source file
 *        version : v1.x
 *-----------------------------------------------------------------------------
 */

#include "cs_press.h"

const char *cs_driver_ver = "1.9";

#define PROC_FOPS_NUM  56//53//48//46//42//41
#define PROC_NAME_LEN  50

#if 0
#define FW_ACTION_HOTPLUG true
#else

// #define KERNEL_4_1_5
#ifndef fallthrough
# ifdef __has_attribute
#  if __has_attribute(__fallthrough__)
#   define fallthrough __attribute__((__fallthrough__))
#  else
#   define fallthrough do {} while (0)  /* fallthrough */
#  endif
# else
#  define fallthrough do {} while (0)  /* fallthrough */
# endif
#endif

#endif

#ifndef KERNEL_4_1_5
#define FOPS_ARRAY(_open, _write) \
{\
    .proc_open = _open,\
    .proc_read = seq_read,\
    .proc_release = single_release,\
    .proc_write = _write,\
}
#else
#define FOPS_ARRAY(_open, _write) \
{\
    .owner = THIS_MODULE,\
    .open = _open,\
    .read = seq_read,\
    .llseek = seq_lseek,\
    .release = single_release,\
    .write = _write,\
}
#endif

static struct mutex    i2c_rw_lock;
static DEFINE_MUTEX(i2c_rw_lock);

static struct cs_press_t g_cs_press;
static struct cs_press_event_dev_t g_cs_press_event_dev;

#ifdef INT_SET_EN
static DECLARE_WAIT_QUEUE_HEAD(cs_press_waiter);
static int cs_press_int_flag;

int cs_press_irq_gpio;
int cs_press_irq_num;

/* 1 enable,0 disable,  need to confirm after register eint */
static int cs_irq_flag = 1;
#ifdef INPUT_SET_EN
struct input_dev *cs_input_dev;
#endif
#endif
/* fuction definition start */
#ifdef INT_SET_EN
static void cs_irq_enable(void);
static void cs_irq_disable(void);
#endif

char cs_static_register_event_interaction_interrupt_read(unsigned int lenth);
static signed short int cal_check_sum(unsigned char *data, unsigned char len);
static void cs_press_event_updata(struct cs_press_event_data *data);

void cs_press_struct_init(void)
{
    g_cs_press.update_type = HIGH_VER_FILE_UPDATE; /* 1:force update, 0:to higher ver update */
    g_cs_press.updating_flag = 0;
}

/**@brief     read n reg datas from reg_addr.
 * @param[in]  dev:      cs_press device struct.
 * @param[in]  reg_addr: register addr
 * @param[in]  len:      read data lenth
 * @param[out] buf:     read data buffer addr.
 * @return     i2c_transfer status
 *             OK:      return num of send data
 *             err:     return err code
 */
static int cs_i2c_read_bytes(struct i2c_client *client, unsigned char reg_addr,
                                    void *buf, unsigned int len)
{
    int ret = 0;
    struct i2c_msg msg[2];
    struct i2c_adapter *adapter = client->adapter;
    int i = 5;

    if (buf == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (len == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    /* msg[0] send first addr for read */
    msg[0].addr = client->addr;            /* cs_press addr */
    msg[0].flags = 0;                      /* send flag */
    msg[0].buf = &reg_addr;                /* reg addr */
    msg[0].len = 1;                        /* reg lenth */

    /* msg[1]read data */
    msg[1].addr = client->addr;
    msg[1].flags = I2C_M_RD;               /* read flag */
    msg[1].buf = buf;
    msg[1].len = len;
    mutex_lock(&i2c_rw_lock);
    do {
        ret = i2c_transfer(adapter, msg, sizeof(msg) / sizeof(struct i2c_msg));
        if (ret <= 0) {
            LOG_ERR("i2c read failed! err_code:%d\n", ret);
        } else {
            break;
        }
        i--;
    } while (i > 0);
    mutex_unlock(&i2c_rw_lock);
    return ret;
}

 /**@brief    send multi datas to reg_addr.
  * @param[in]  dev:      cs_press device struct.
  * @param[in]  reg_addr: register addr
  * @param[in]  len:      send data lenth
  * @param[out] buf:     send data buffer addr.
  * @return     i2c_transfer status
  *             OK:      return num of send data
  *             err:     return err code
  */
static int cs_i2c_write_bytes(struct i2c_client *client, unsigned char reg_addr,
                                      unsigned char *buf, unsigned char len)
{
    int ret = 0;
    unsigned char *t_buf = NULL;
    struct i2c_msg msg;
    struct i2c_adapter *adapter = client->adapter;
    int i = 5;

    if (buf == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (len == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    t_buf = (unsigned char *)kmalloc(len + sizeof(reg_addr), GFP_KERNEL);
    if (!t_buf) {
        LOG_ERR("kmalloc  failed\n");
        return -1;
    }
    t_buf[0] = reg_addr;            /* register first addr */
    memcpy(&t_buf[1], buf, len);      /* copy send data to b[256] */

    msg.addr = client->addr;
    msg.flags = 0;                  /* write flag */
    msg.buf = t_buf;
    msg.len = len + 1;
    mutex_lock(&i2c_rw_lock);
    do {
        ret = i2c_transfer(adapter, &msg, 1);
        if (ret <= 0) {
            LOG_ERR("i2c write failed! err_code:%d\n", ret);
        } else if (ret > 0) {
            break;
        }
        i--;
    } while (i > 0);
    mutex_unlock(&i2c_rw_lock);
    kfree(t_buf);
    return ret;
}

/**@brief      read n reg datas from reg_addr.
 * @param[in]  dev:         cs_press device struct.
 * @param[in]  reg_addr:    register addr,addr type is word type
 * @param[in]  len:         read data lenth
 * @param[out] buf:         read data buffer addr.
 * @return     i2c_transfer status
 *             OK:      return num of send data
 *             err:     return err code
 */
static int cs_i2c_read_bytes_by_u16_addr(struct i2c_client *client, unsigned short reg_addr,
                                                     void *buf, int len)
{
    int ret = 0;
    unsigned char reg16[2];
    struct i2c_msg msg[2];
    struct i2c_adapter *adapter = client->adapter;

    if (buf == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (len == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }

    reg16[0] = (reg_addr >> 8)&0xff;
    reg16[1] = reg_addr & 0xff;
    /* msg[0] send first addr for read */
    msg[0].addr = client->addr;            /* cs_press addr */
    msg[0].flags = 0;                      /* send flag */
    msg[0].buf = reg16;                    /* reg addr */
    msg[0].len = sizeof(reg16);            /* reg lenth:2*byte */

    /* msg[1]read data */
    msg[1].addr = client->addr;
    msg[1].flags = I2C_M_RD;               /* read flag */
    msg[1].buf = buf;
    msg[1].len = len;

    ret = i2c_transfer(adapter, msg, 2);
    if (ret == 2) {
        ret = 0;
    } else {
        LOG_ERR("i2c read failed! err_code:%d\n", ret);
    }
    return ret;
}

/**@brief    send multi datas to reg_addr.
 * @param[in] dev:      cs_press device struct.
 * @param[in] reg_addr: register addr
 * @param[in] len:      send data lenth
 * @param[out] buf:     send data buffer addr.
 * @return     i2c_transfer status
 *             OK:   return num of send data
 *             err:  return err code
 */
static int cs_i2c_write_bytes_by_u16_addr(struct i2c_client *client, unsigned short reg_addr,
                                                       unsigned char *buf, unsigned char len)
{
    int ret = 0;
    unsigned char *t_buf = NULL;
    struct i2c_msg msg;
    struct i2c_adapter *adapter = client->adapter;

    if (buf == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (len == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    t_buf = (unsigned char *)kmalloc(len + sizeof(reg_addr), GFP_KERNEL);
    if (!t_buf) {
        LOG_ERR("kmalloc  failed\n");
        return -1;
    }

    t_buf[0] = (reg_addr >> 8)&0xff; /* register first addr */
    t_buf[1] = reg_addr & 0xff;
    memcpy(&t_buf[2], buf, len);       /* copy send data to b[256] */

    msg.addr = client->addr;
    msg.flags = 0;                   /* write flag */

    msg.buf = t_buf;
    msg.len = len + 2;
    ret = i2c_transfer(adapter, &msg, 1);
    if (ret < 0) {
        LOG_ERR("i2c write failed! err_code:%d\n", ret);
    }
    kfree(t_buf);
    return ret;
}

/**
 * @brief      iic write funciton
 * @param[in]  regAddress: reg data
 * @param[in]  dat:        point to data to write
 * @param[in]  length:     write data length
 * @retval     0:success, < 0: fail
 */
static int cs_press_iic_write(unsigned char regAddress, unsigned char *dat, unsigned int length)
{
    int ret = 0;

    if (dat == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (length == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    ret = cs_i2c_write_bytes(g_cs_press.client, regAddress, dat, length);
    if (ret < 0) {
        return -1;
    }
    return 0;
}

/**
 * @brief       iic read funciton
 * @param[in]   regAddress: reg data,
 * @param[out]  dat:        read data buffer,
 * @param[in]   length:     read data length
 * @retval      0:success, -1: fail
 */
static int cs_press_iic_read(unsigned char regAddress, unsigned char *dat, unsigned int length)
{
    int ret = 0;

    if (dat == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (length == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    /* user program */
    ret = cs_i2c_read_bytes(g_cs_press.client, regAddress, dat, length);
    if (ret < 0) {
        LOG_ERR("cs_i2c_read_bytes err\n");
        return -1;
    }
    return 0;
}

/**
 * @brief  iic write funciton
 * @param[in]  regAddress: reg data,
 * @param[in]  *dat:       point to data to write,
 * @param[in]  length:     write data length
 * @retval 0:success, -1: fail
 */
static int cs_press_iic_write_double_reg(unsigned short regAddress,
                                                     unsigned char *dat, unsigned int length)
{
    int ret = 0;

    if (dat == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (length == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    /* user program */
    ret = cs_i2c_write_bytes_by_u16_addr(g_cs_press.client, regAddress, dat, length);
    return ret;
}

/**
 * @brief      iic read funciton
 * @param[in]  regAddress: reg data,
 * @param[out] *dat:       read data buffer,
 * @param[in]  length:     read data length
 * @retval 0:success, -1: fail
 */
static int cs_press_iic_read_double_reg(unsigned short regAddress,
                                                    unsigned char *dat, unsigned int length)
{
    int ret = 0;

    if (dat == NULL) {
        LOG_ERR("input buf is NULL\n");
        return -1;
    }
    if (length == 0) {
        LOG_ERR("input len is invalid,len = 0\n");
        return -1;
    }
    /* user program */
    ret = cs_i2c_read_bytes_by_u16_addr(g_cs_press.client, regAddress, dat, length);
    return ret;
}

/**
 * @brief      delay function
 * @param[in]  time_ms: delay time, unit:ms
 * @retval     None
 */
static void cs_press_delay_ms(unsigned int time_ms)
{
    msleep(time_ms);
}

#if !RSTPIN_RESET_ENABLE
/**
 * @brief  cs_press_power_up
 * @param  None
 * @retval None
 */
static void cs_press_power_up(void)
{
    /* user program */
    #if 0
    if (gpio_is_valid(g_cs_press.power_gpio)) {
        gpio_set_value(g_cs_press.power_gpio, RST_GPIO_HIGH);
    } else {
        LOG_ERR("gpio rst is invalid\n");
    }
    #endif
}

/**
 * @brief  ic power down function
 * @param  None
 * @retval None
 */
static void cs_press_power_down(void)
{
    /* user program */
    #if 0
    if (gpio_is_valid(g_cs_press.power_gpio)) {
        gpio_set_value(g_cs_press.power_gpio, RST_GPIO_LOW);
    } else {
        LOG_ERR("gpio rst is invalid\n");
    }
    #endif
}
#endif

#if RSTPIN_RESET_ENABLE
/**
 * @brief  ic rst pin set high
 * @param  None
 * @retval None
 */
static void cs_press_rstpin_high(void)
{
    /* user program */
    #if 1
    if (gpio_is_valid(g_cs_press.rst_gpio)) {
        gpio_set_value(g_cs_press.rst_gpio, RST_GPIO_HIGH);
    } else {
        LOG_ERR("gpio rst is invalid\n");
    }
    #endif
}

/**
 * @brief  ic rst pin set low
 * @param  None
 * @retval None
 */
static void cs_press_rstpin_low(void)
{
    /* user program */
    #if 1
    if (gpio_is_valid(g_cs_press.rst_gpio)) {
        gpio_set_value(g_cs_press.rst_gpio, RST_GPIO_LOW);
    } else {
        LOG_ERR("gpio rst is invalid\n");
    }
    #endif
}
#endif
/**
 * @brief      iic function test
 * @param[in]  test_data: test data
 * @retval     0:success, -1: fail
 */
int cs_press_iic_rw_test(unsigned char test_data)
{
    int ret = 0;
    unsigned char retry = RETRY_NUM;
    unsigned char read_data = 0;
    unsigned char write_data = test_data;

    do {
        cs_press_iic_write(AP_RW_TEST_REG, &write_data, 1);
        cs_press_iic_read(AP_RW_TEST_REG, &read_data, 1);
        ret = 0;
        retry--;
        if (read_data != write_data) {
            ret = -1;
            LOG_ERR("iic test failed,w:%d,rd:%d  %d\n", write_data, read_data, ret);
            cs_press_delay_ms(1);
        } else {
            LOG_DEBUG("iic test ok,w:%d,rd:%d\n", write_data, read_data);
            retry = 0;
        }
    } while (retry > 0);
    return ret;
}

/**
 * @brief  wakeup iic
 * @param  None
 * @retval 0:success, -1: fail
 */
static char cs_press_wakeup_iic(void)
{
    int ret = 0;

    ret = cs_press_iic_rw_test(0x67);
    return (char)ret;
}

#ifdef INT_SET_EN
#ifdef INPUT_SET_EN
/**
 * @brief    input system register
 * @param
 * @retval none
 */
void fml_input_dev_init(void)
{
    int ret = 0;

    cs_input_dev = input_allocate_device();
    if (cs_input_dev != NULL) {
        cs_input_dev->name = CS_PRESS_NAME;
        __set_bit(EV_KEY, cs_input_dev->evbit);
        __set_bit(KEY_HOME, cs_input_dev->keybit);
        __set_bit(KEY_VOLUMEUP, cs_input_dev->keybit);
        __set_bit(KEY_VOLUMEDOWN, cs_input_dev->keybit);
        __set_bit(KEY_POWER, cs_input_dev->keybit);
        ret = input_register_device(cs_input_dev);
        if (ret != 0)
            LOG_ERR("input register device error = %d\n", ret);
    }
}

/**
 * @brief    input system unregister
 * @param
 * @retval none
 */
void fml_input_dev_exit(void)
{
    /* release input_dev */
    input_unregister_device(cs_input_dev);
    input_free_device(cs_input_dev);
}
#endif
/**
 * @brief    cs_irq_enable
 * @param
 * @retval
 */
static void cs_irq_enable(void)
{
    if (cs_irq_flag == 0) {
        cs_irq_flag++;
        enable_irq(cs_press_irq_num);
    } else {
        LOG_ERR("cs_press Eint already enabled!\n");
    }
    // LOG_ERR("Enable irq_flag=%d\n", cs_irq_flag);
}

/**
 * @brief    cs_irq_disable
 * @param
 * @retval
 */
static void cs_irq_disable(void)
{
    if (cs_irq_flag == 1) {
        cs_irq_flag--;
        disable_irq_nosync(cs_press_irq_num);
    } else {
        LOG_ERR("cs_press Eint already disabled!\n");
    }
    // LOG_ERR("Disable irq_flag=%d\n", cs_irq_flag);
}

/**
 * @brief    cs_press_interrupt_handler
 * @param
 * @retval
 */
static irqreturn_t cs_press_interrupt_handler(int irq, void *dev_id)
{
    // printk("cs_press entry irq ok.\n");

     // 如果标志已经为1，说明上次中断还没处理完
    if (cs_press_int_flag == 1) {
        return IRQ_HANDLED;
    }
    cs_press_int_flag = 1;
    cs_irq_disable();
    wake_up_interruptible(&cs_press_waiter);

    return IRQ_HANDLED;
}

/**
 * @brief    key event  handler
 * @param
 * @retval
 */
void fml_key_report(void)
{
    char ret = 0;
    int num;
    unsigned char read_temp[STATIC_EVENT_BYTE_NUM] = {0};
    short event_regdata[(STATIC_EVENT_BYTE_NUM-2)/2] = {0};
    signed short int checksum = 0;
    struct cs_press_event_data event_data;
    struct timespec64 current_time;
    // char event_data_out[500] = {0};
    // int pln = 0;

     /* 检测到低电平中断，执行一次读取0x20接口 */
    // cs_static_register_event_interaction_interrupt_read(1);
    // LOG_INFO("fml_key_report.\n");
    /* event interaction */
    ret = cs_press_iic_read(AP_STATIC_EVENT_REG, read_temp, STATIC_EVENT_BYTE_NUM);
    if (ret == 0) {
        checksum = cal_check_sum(read_temp, STATIC_EVENT_BYTE_NUM-2);  /* 计算校验和 */
        if (checksum == (short int)(((read_temp[STATIC_EVENT_BYTE_NUM-1]<<8)&0xff00)|
                        read_temp[STATIC_EVENT_BYTE_NUM-2])) {
            for (num = 0; num < (STATIC_EVENT_BYTE_NUM-2)/2; num++) {
                event_regdata[num] = ((short)(read_temp[2*num+0] & 0xff) |
                                    (short)((read_temp[2*num+1]<<8) & 0xff00));
                // pln += sprintf(event_data_out+pln, "%d,", event_regdata[num]);
            }
            // printk("%s\r\n", event_data_out);
        } else {
            /* checksum校验失败 */
            LOG_ERR("event check error...\r\n");
            goto EVENT_FAIL;
        }
    } else {
        LOG_ERR("IIC read event err\n");
        goto EVENT_FAIL;
    }
    /* 获取事件 */
    event_data.action = event_regdata[0];
    event_data.area = event_regdata[1];
    event_data.level = event_regdata[2];

    /* 获取时间戳 */
    ktime_get_real_ts64(&current_time);
    event_data.timestamp = current_time.tv_sec * 1000 + current_time.tv_nsec / 1000000;

    /* 上报事件 */
    cs_press_event_updata(&event_data);


EVENT_FAIL:
    return ;
}

/**
 * @brief    cs_press_event_handler
 * @param
 * @retval
 */
static int cs_press_event_handler(void *unused)
{

    do {
        wait_event_interruptible(cs_press_waiter, cs_press_int_flag != 0);

        fml_key_report();

        cs_irq_enable();

        cs_press_int_flag = 0;
        
    } while (!kthread_should_stop());
    
    return 0;
}

/**
 * @brief
 * @param
 * @retval
 */
void eint_init(void)
{
    init_waitqueue_head(&cs_press_waiter);

    kthread_run(cs_press_event_handler, 0, CS_PRESS_NAME);
    cs_irq_disable();
    LOG_ERR("init_irq ok");

#ifdef INPUT_SET_EN
    fml_input_dev_init();
#endif
    /* 初始使能中断 */
    if (cs_irq_flag == 0) {
        cs_irq_flag++;
        enable_irq(cs_press_irq_num);
        LOG_INFO("Initial interrupt enabled\n");
    }
}

void eint_exit(void)
{
#ifdef INPUT_SET_EN
    fml_input_dev_exit();
#endif
}
#endif
/**
 * @brief  clean debug mode reg, debug ready reg
 * @param  None
 * @retval 0:success, -1: fail
 */
static char cs_press_clean_debugmode(void)
{
    char ret = 0;
    unsigned char temp_data = 0;

    ret = cs_press_iic_write(DEBUG_MODE_REG, &temp_data, 1);
    if (ret < 0) {
        LOG_ERR("DEBUG_MODE_REG write failed\n");
        return -1;
    }
    ret = cs_press_iic_write(DEBUG_READY_REG, &temp_data, 1);
    if (ret < 0) {
        LOG_ERR("DEBUG_READY_REG write failed\n");
        return -1;
    }
    return 0;
}

/**
 * @brief  set debug mode reg
 * @param  mode_num: debug mode num data
 * @retval 0:success, -1: fail
 */
static char cs_press_set_debugmode(unsigned char mode_num)
{
    int ret = 0;

    ret = cs_press_iic_write(DEBUG_MODE_REG, &mode_num, 1);
    if (ret < 0) {
        LOG_ERR("DEBUG_MODE_REG write failed\n");
        return -1;
    }
    return 0;
}

/**
 * @brief  set debug ready reg
 * @param  ready_num: debug ready num data
 * @retval 0:success, -1: fail
 */
static char cs_press_set_debugready(unsigned char ready_num)
{
    int ret = 0;

    ret = cs_press_iic_write(DEBUG_READY_REG, &ready_num, 1);
    if (ret < 0) {
        LOG_ERR("DEBUG_READY_REG write failed\n");
        return -1;
    }
    return 0;
}

/**
 * @brief  get debug ready reg data
 * @param  None
 * @retval ready reg data
 */
static unsigned char cs_press_get_debugready(void)
{
    int ret = 0;
    unsigned char ready_num = 0;

    ret = cs_press_iic_read(DEBUG_READY_REG, &ready_num, 1);
    if (ret < 0) {
        ready_num = 0;
    }
    return ready_num;
}

/**
 * @brief      write debug data
 * @param[in]  *debugdata: point to data buffer,
 * @param[in]  length:     write data length
 * @retval     0:success, -1: fail
 */
static char cs_press_write_debugdata(unsigned char *debugdata, unsigned char length)
{
    int ret = 0;

    ret = cs_press_iic_write(DEBUG_DATA_REG, debugdata, length);
    if (ret < 0) {
        LOG_ERR("DEBUG_DATA_REG write failed\n");
        return (char)-1;
    }
    return 0;
}

/**
 * @brief  read debug data
 * @param  *debugdata: point to data buffer, length: write data length
 * @retval 0:success, -1: fail
 */
static char cs_press_read_debugdata(unsigned char *debugdata, unsigned char length)
{
    int ret = 0;

    if (debugdata == NULL) {
        LOG_ERR("ERR:buf is NULL\n");
        return (char)-1;
    }
    if (length == 0) {
        LOG_ERR("ERR:read lenth = 0\n");
        return (char)-1;
    }
    ret = cs_press_iic_read(DEBUG_DATA_REG, debugdata, length);
    if (ret < 0) {
        LOG_ERR("DEBUG_DATA_REG read failed\n");
        return (char)-1;
    }
    return 0;
}

#if 0
/**
 * @brief  soft_reset the device
 * @param  None
 * @retval 0:success, -1: fail
 */
static char cs_press_soft_reset_device(void)
{
    char ret = 0;
    unsigned char retry = RETRY_NUM;
    /* M series required write value 0xcc */
    unsigned char temp_data = 0xcc;

    /* repeatly reset including first time i2c wake up */
    do {
        if (ret != 0) {
            cs_press_delay_ms(1);
        }
        ret = cs_press_iic_write(AP_RESET_MCU_REG, &temp_data, 1);
    } while ((ret != 0) && (retry--));

    return ret;
}
#endif

/**
 * @brief  reset ic
 * @param  None
 * @retval 0:success, -1: fail
 */
char cs_press_reset_ic(void)
{
    char ret = 0;

    rt_mutex_lock(&(g_cs_press.client->adapter->bus_lock));
    #if RSTPIN_RESET_ENABLE
        cs_press_rstpin_high();
        cs_press_delay_ms(10);
        cs_press_rstpin_low();
        cs_press_delay_ms(160);

    #else
        /* hw reset ic */
        cs_press_power_down();
        cs_press_delay_ms(50);
        cs_press_power_up();
        cs_press_delay_ms(160);

    #endif
    rt_mutex_unlock(&(g_cs_press.client->adapter->bus_lock));
    return ret;
}

void set_device_updating_flag(unsigned char val)
{
    g_cs_press.updating_flag = val;
}

unsigned char  get_device_updating_flag(void)
{
    return g_cs_press.updating_flag;
}
/**
 * @brief      forced firmware update
 * @param[in]  *fw_array: point to fw hex array
 * @retval     0:success, -1: fail
 */
char cs_press_fw_force_update(const unsigned char *fw_array)
{
    unsigned int i = 0;
    unsigned int j = 0;
    int ret = 0;
    char result = 0;
    unsigned int fw_code_length = 0;
    unsigned int fw_block_num_w = 0;
    unsigned int fw_block_num_r = 0;
    const unsigned char *fw_code_start = NULL;
    unsigned int fw_count = 0;
    unsigned char fw_read_code[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char boot_fw_write_cmd[BOOT_CMD_LENGTH] = BOOT_FW_WRITE_CMD;
    unsigned char boot_fw_wflag_cmd[BOOT_CMD_LENGTH] = BOOT_FW_WFLAG_CMD;
    unsigned char page_end = 0;

#ifdef INT_SET_EN
    cs_irq_disable(); /* close enit irq. */
#endif
    /* fw init */
    fw_code_length = ((((unsigned short)fw_array[FW_ADDR_CODE_LENGTH+0]<<8)&0xff00)|
                      fw_array[FW_ADDR_CODE_LENGTH+1]);
    fw_code_start = &fw_array[FW_ADDR_CODE_START];
    fw_block_num_w = fw_code_length/FW_ONE_BLOCK_LENGTH_W;
    fw_block_num_r = fw_code_length/FW_ONE_BLOCK_LENGTH_R;

    if (fw_code_length % 128) {
        LOG_INFO("fw is not 128*\n");
        goto FLAG_FW_FAIL;
    }
    page_end = fw_code_length % 256;
    cs_press_reset_ic();
    /* send fw write cmd */
    cs_press_iic_write_double_reg(BOOT_CMD_REG, boot_fw_write_cmd, BOOT_CMD_LENGTH);
    cs_press_delay_ms(2000);    /* waiting flash erase */
    /* send fw code */
    fw_count = 0;
    for (i = 0; i < fw_block_num_w; i++) {
        ret = cs_press_iic_write_double_reg(i*FW_ONE_BLOCK_LENGTH_W,
                                            (unsigned char *)fw_code_start + fw_count,
                                            FW_ONE_BLOCK_LENGTH_W);
        fw_count += FW_ONE_BLOCK_LENGTH_W;
        if (ret < 0) {
            LOG_ERR("ERR:iic write failed\n");
            result = (char)-1;
            goto FLAG_FW_FAIL;
        }
        cs_press_delay_ms(10);
    }
    /* read & check fw code */
    fw_count = 0;
    for (i = 0; i < fw_block_num_r; i++) {
        /* read code data */
        ret = cs_press_iic_read_double_reg(i*FW_ONE_BLOCK_LENGTH_R,
                                           fw_read_code, FW_ONE_BLOCK_LENGTH_R);
        if (ret < 0) {
            LOG_ERR("ERR:iic write failed\n");
            result = (char)-1;
            goto FLAG_FW_FAIL;
        }
        /* check code data */
        for (j = 0; j < FW_ONE_BLOCK_LENGTH_R; j++) {
            if (fw_read_code[j] != fw_code_start[fw_count+j]) {
                LOG_ERR("ERR:check code data failed\n");
                result = (char)-1;
                goto FLAG_FW_FAIL;
            }
        }
        fw_count += FW_ONE_BLOCK_LENGTH_R;
        cs_press_delay_ms(5);
    }
    if (page_end > 0) {
        /* read code data */
        ret = cs_press_iic_read_double_reg(fw_block_num_r*FW_ONE_BLOCK_LENGTH_R, fw_read_code, 128);
        if (ret < 0) {
            LOG_ERR("ERR:iic write failed\n");
            result = (char)-1;
            goto FLAG_FW_FAIL;
        }
        /* check code data */
        for (j = 0; j < 128; j++) {
            if (fw_read_code[j] != fw_code_start[fw_count+j]) {
                LOG_ERR("ERR:check code data failed\n");
                result = (char)-1;
                goto FLAG_FW_FAIL;
            }
        }
        cs_press_delay_ms(5);
    }

    /* send fw flag cmd */
    cs_press_iic_write_double_reg(BOOT_CMD_REG, boot_fw_wflag_cmd, BOOT_CMD_LENGTH);
    cs_press_delay_ms(50);
    /* reset */
    cs_press_reset_ic();
    /* check fw version */
    cs_press_delay_ms(300); /* skip boot */
    ret = cs_press_iic_read(AP_VERSION_REG, fw_read_code, CS_FW_VERSION_LENGTH);

    LOG_INFO("update version:%d %d %d %d,read version:%d %d %d %d\n", fw_array[FW_ADDR_VERSION+0], 
            fw_array[FW_ADDR_VERSION+1], fw_array[FW_ADDR_VERSION+2], fw_array[FW_ADDR_VERSION+3], 
            fw_read_code[0], fw_read_code[1], fw_read_code[2], fw_read_code[3]);

    if((fw_read_code[0]!=fw_array[FW_ADDR_VERSION+0]) || (fw_read_code[1]!=fw_array[FW_ADDR_VERSION+1])
    || (fw_read_code[2]!=fw_array[FW_ADDR_VERSION+2]) || (fw_read_code[3]!=fw_array[FW_ADDR_VERSION+3])){

        LOG_ERR("ERR:fw_read_version != fw_default_version\n");
        result = (char)-1;
        goto FLAG_FW_FAIL;
    } else {
        LOG_INFO("update success\n");
    }
FLAG_FW_FAIL:
#ifdef INT_SET_EN
    cs_irq_enable(); /* open enit irq. */
#endif
    return result;
}


/**
 * @brief      firmware high version update
 * @param[in]  *fw_array: point to fw hex array
 * @retval     0:success, -1: fail, 1: no need update
 */
char cs_press_fw_high_version_update(const unsigned char *fw_array)
{
    int ret = 0;
    char result = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    char flag_update = 0;   /* 0: no need update fw, 1: need update fw */
    unsigned char retry = RETRY_NUM;

    cs_press_delay_ms(300); /* skip boot jump time */

    cs_press_wakeup_iic(); /* iic wakeup test */

    /* read ap version */
    ret = cs_press_iic_read(AP_VERSION_REG, read_temp, CS_FW_VERSION_LENGTH);

    if (ret >= 0) {

        /* compare */
        if((read_temp[0]!=fw_array[FW_ADDR_VERSION+0]) || (read_temp[1]!=fw_array[FW_ADDR_VERSION+1]) 
        || (read_temp[2]!=fw_array[FW_ADDR_VERSION+2]) || (read_temp[3]!=fw_array[FW_ADDR_VERSION+3])){
            flag_update = 1;
        }
    } else {
        flag_update = 1;
        LOG_ERR("read AP_VERSION_REG failed\n");
    }

    if (flag_update == 0) {
        LOG_INFO("no need update, to be updated version and read version is same: %d %d %d %d\n", 
                read_temp[0], read_temp[1], read_temp[2], read_temp[3]);
 
        return 1;   /* no need update */
    }
    /* update fw */
    LOG_INFO("need updata, to be update version:%d %d %d %d,read version:%d %d %d %d\n", 
        fw_array[FW_ADDR_VERSION+0], fw_array[FW_ADDR_VERSION+1], fw_array[FW_ADDR_VERSION+2], 
        fw_array[FW_ADDR_VERSION+3], read_temp[0], read_temp[1], read_temp[2], read_temp[3]);

    retry = RETRY_NUM;
    do {
        result = cs_press_fw_force_update(fw_array);
        if (result < 0 || result >= 0x80) {
            LOG_ERR("update failed,ret:%d\n", result);
        }
    } while ((result != 0) && (retry--));
    LOG_INFO("update finished.\n");

    return result;
}

/**
 * @brief    fml_firmware_send_data
 * @param
 * @retval   none
 */
int fml_firmware_send_data(unsigned char *data, int len)
{
    int fw_body_len = 0;
    int fw_len = 0;
    int ret = 0;
    char result = 0;

    if (data == NULL) {
        ret = -1;
        LOG_ERR("data buffer null:\n");
        goto exit_fw_buf;
    }
    fw_body_len = ((int)data[FW_ADDR_CODE_LENGTH]<<8)|((int)data[FW_ADDR_CODE_LENGTH+1]);
    fw_len = fw_body_len + 256;
    LOG_INFO("[fw file len:%x,fw body len: %x]\n", len, fw_body_len);
    if (fw_body_len <= 0 || fw_body_len > FW_UPDATA_MAX_LEN) {
        LOG_ERR("[err!fw body len err!len=%x]\n", len);
        ret = -1;
        goto exit_fw_buf;
    }
    if (fw_len != len) {
        LOG_ERR("[err!fw file len err! len=%x]\n", fw_len);
        ret = -1;
        goto exit_fw_buf;
    }
    set_device_updating_flag(1);
    if (g_cs_press.update_type == FORCE_FILE_UPDATE) {
        result = cs_press_fw_force_update(data);
        g_cs_press.update_type = HIGH_VER_FILE_UPDATE;
    } else {
        result = cs_press_fw_high_version_update(data);
    }
    set_device_updating_flag(0);
    if (result < 0 || result >= 0x80) {
        ret  = -1;
        LOG_ERR("Burning firmware fails\n");
    }
exit_fw_buf:
    LOG_INFO("end\n");
    return ret;
}

/**
 * @brief    fml_firmware_config_cb
 * @param
 * @retval   none
 */
static void fml_firmware_config_cb(const struct firmware *cfg, void *ctx)
{
    int fw_error = 0;

    if (cfg) {
        fw_error = fml_firmware_send_data((unsigned char *)cfg->data, cfg->size);
        if (fw_error) {
            LOG_ERR("firmware send data err:%d\n", fw_error);
            goto err_release_cfg;
        }
    }
err_release_cfg:
    release_firmware(cfg);
    cs_press_delay_ms(10);
    LOG_INFO("end\n");
}


/**
 * @brief    firmware update by file
 * @param
 * @retval 0:success, -1: fail,1:no need update
 */
int fml_fw_update_by_file(void)
{
    int ret_error = 0;
    struct cs_press_t *fw_st = NULL;

    fw_st = devm_kzalloc(&(g_cs_press.client->dev), sizeof(*fw_st), GFP_KERNEL);
    if (!fw_st) {
        LOG_ERR("devm_kzalloc failed\n");
        return -1;
    }
    fw_st->client = g_cs_press.client;
    ret_error = request_firmware_nowait(THIS_MODULE, true, FW_FILE_NAME,
                                        &(g_cs_press.client->dev), GFP_KERNEL,
                                        fw_st, fml_firmware_config_cb);
    devm_kfree(&(g_cs_press.client->dev), fw_st);
    if (ret_error) {
        LOG_ERR("request_firmware_nowait failed:%d\n", ret_error);
        return -1;
    }
    LOG_INFO("end\n");
    return 0;
}

#if 0
/**
 * @brief  fml_fw_update_by_array
 * @param
 * @retval 0:success, -1: fail
 */
int fml_fw_update_by_array(void)
{
    char ret = 0;
    char retry = RETRY_NUM;

    cs_press_wakeup_iic();
    do {
        ret = cs_press_fw_high_version_update(cs_default_fw_array);
        if (ret < 0) {
            LOG_ERR("update failed,ret:%d\n", ret);
        }
    } while ((ret != 0) && (retry--));

    return ret;
}
#endif

/**
 * @brief  wake up device
 * @param  None
 * @retval 0:success, -1: fail
 */
char cs_press_set_device_wakeup(void)
{
    char ret = 0;
    unsigned char retry = RETRY_NUM;
    unsigned char temp_data = 1;

    do {
        if (ret != 0) {
            cs_press_delay_ms(1);
        }
        ret = cs_press_iic_write(AP_WAKEUP_REG, &temp_data, 1);
    } while ((ret != 0) && (retry--));
    return ret;
}

/**
 * @brief  put the device to sleep
 * @param  None
 * @retval 0:success, -1: fail
 */
char cs_press_set_device_sleep(void)
{
    char ret = 0;
    unsigned char retry = 5;
    char i;
    /* 0=FTM 0x01=write flag 0xFF=check sum */
    unsigned char sleep_cmd[3] = {0x00, 0x01, 0xFF};
    unsigned char read_data[3] = {0x00, 0xFF, 0xFF};

    for (i = 0; i < retry; i++) {
        ret = cs_press_iic_write(AP_RW_WORK_MODE_REG, sleep_cmd, 3);
        if (ret == 0) {
            ret = -1;
            cs_press_delay_ms(1);
            if (cs_press_iic_read(AP_RW_WORK_MODE_REG, read_data, 3) == 0) {
                if ((read_data[0] == 0) && ((read_data[1] + read_data[2]) == 0)) {
                    ret = 0;
                    break;
                }
            }
        }
        cs_press_delay_ms(1);
    }
    return ret;
}

char cs_read_boot_version(unsigned char *version_data)
{
    char ret = 0;

    if (version_data == NULL) {
        LOG_ERR("point version_data is NULL\n");
        return -1;
    }
    cs_press_reset_ic();
    ret = cs_press_iic_read_double_reg(0xF100, version_data, 4);
    return ret;
}

#if 1
/**
 * @brief  init
 * @param  None
 * @retval 0:success, -1: fail
 */
char cs_press_init_update(void)
{
    char ret = 0;
    char i;
    unsigned char boot_ver_buf[4];
    LOG_DEBUG("cs driver ver %s\n", cs_driver_ver);
    for (i = 0; i < 3; i++) {
        if (cs_read_boot_version(boot_ver_buf) >= 0) {
            if (boot_ver_buf[0] == BOOT_TYPE_V) {
                LOG_INFO("boot version %02x %02x %02x %02x, TYPE %02x\n",
			 boot_ver_buf[0], boot_ver_buf[1],
			 boot_ver_buf[2], boot_ver_buf[3], BOOT_TYPE_V);
                break;
            }
        } else {
            LOG_ERR("read boot version err %d\n", i);
        }
    }
    if (i >= 3) {
        LOG_ERR("chipid err return\n");
        return -1;
    }
    /* reset ic */
    /* check whether need to update ap fw */
    ret = fml_fw_update_by_file();
    /* ret = fml_fw_update_by_array(); */

    if (ret >= 0) {
        return 0;
    }
    return ret;
}
#endif

#if 0
static ssize_t fml_fw_update_by_array_show(struct device *dev,
                struct device_attribute *attr, char *buf)
{
    ssize_t ret = 0;
    int result = 0;

    result = fml_fw_update_by_array();
    if (result >= 0)
        ret = sprintf(buf, "%d,pass!\n", result);
    else
        ret = sprintf(buf, "%d,failed!\n", result);

    LOG_ERR("%s\n", buf);
    return ret+1;
}
#endif

static int cs_proc_rw_reg_show(struct seq_file *m, void *v)
{
    int i = 0;

    if ((g_cs_press.read_reg_len != 0) && (g_cs_press.read_reg_len < 255)) {
        for (i = 0; i < g_cs_press.read_reg_len; i++) {
            seq_printf(m, "%02x ", g_cs_press.read_reg_data[i]);
        }
        seq_printf(m, "\n");
    } else {
        seq_printf(m, "rw reg failed\n");
    }
    return 0;
}

static int cs_proc_rw_reg_open(struct inode *inode, struct file *filp)
{
    LOG_INFO("reg open start\n");
    return single_open(filp, cs_proc_rw_reg_show, NULL);
}

static ssize_t cs_proc_rw_reg_write(struct file *file, const char __user *buf,
                                             size_t count, loff_t *offset)
{
    char *kbuf = NULL;
    const char *startpos = NULL;
    unsigned int tempdata = 0;
    const char *lastc = NULL;
    char *firstc = NULL;
    int idx = 0;
    int ret = 0;
    int set_mode = 0;
    unsigned char change_val[32] = {0};

    LOG_INFO("reg write start\n");
    if (count <= 0) {
        LOG_ERR("PARAM invalid\n");
        goto exit;
    }
    kbuf = kzalloc(count, GFP_KERNEL);
    if (!kbuf) {
        goto exit;
    }
    if (copy_from_user(kbuf, buf, count)) {
        goto exit_kfree;
    }
    startpos = kbuf;
    lastc = kbuf + count;
    while (startpos < lastc) {
        LOG_DEBUG("idx:%d\n", idx);
        firstc = strstr(startpos, "0x");
        if (!firstc) {
            LOG_ERR("cant find firstc\n");
            goto exit_kfree;
        }
        firstc[4] = 0;
        ret = kstrtouint(startpos, 0, &tempdata);
        if (ret) {
            LOG_ERR("fail to covert digit\n");
            goto exit_kfree;
        }
        if (idx == 0) {
            set_mode = tempdata;
            LOG_ERR("set_mode:%d\n", set_mode);
        } else {
            change_val[idx - 1] = tempdata;
            LOG_DEBUG("tempdata:%d\n", tempdata);
        }
        startpos = firstc + 5;
        idx++;
        if (set_mode == 0 && idx > 3 && idx >= change_val[0] + 3)
            break;
        else if (set_mode == 1 && idx > 3)
            break;
        else if (set_mode == 2 && idx > 4 && idx >= change_val[0] + 4)
            break;
        else if (set_mode == 3 && idx > 4)
            break;
    }

    cs_press_set_device_wakeup();
    if (set_mode == 0) {
        cs_press_iic_write(change_val[1],
            &change_val[2], (unsigned int)change_val[0]);
        g_cs_press.read_reg_len = 0;
    } else if (set_mode == 1) {
        cs_press_iic_read(change_val[1],
            &g_cs_press.read_reg_data[0], (unsigned int)change_val[0]);
        g_cs_press.read_reg_len = change_val[0];
    } else if (set_mode == 2) {
        cs_press_iic_write_double_reg(((change_val[1]<<8) | change_val[2]),
            &change_val[3], (unsigned int)change_val[0]);
        g_cs_press.read_reg_len = 0;
    } else if (set_mode == 3) {
        cs_press_iic_read_double_reg(((change_val[1]<<8) | change_val[2]),
            &g_cs_press.read_reg_data[0], (unsigned int)change_val[0]);
        g_cs_press.read_reg_len = change_val[0];
    } else {
        g_cs_press.read_reg_len = 0;
    }
exit_kfree:
    kfree(kbuf);
exit:
    return count;
}

static ssize_t cs_proc_iic_rw_test_write(struct file *file, const char __user *buf,
                                                    size_t count, loff_t *offset)
{
    char *kbuf = NULL;
    int ret = 0;
    const char *startpos = NULL;
    char *firstc = NULL;
    unsigned int tempdata = 0;
    char temp_buf[5] = {0};  /* 缓冲区，包含null终止符 */

    if (count <= 0) {
        LOG_ERR("argument err\n");
        goto exit;
    }
    kbuf = kzalloc(count, GFP_KERNEL);
    if (!kbuf) {
        goto exit;
    }
    startpos = kbuf;
    if (copy_from_user(kbuf, buf, count)) {
        goto exit_kfree;
    }
    firstc = strstr(startpos, "0x");
    if (!firstc) {
        LOG_ERR("param format invalid\n");
        goto exit_kfree;
    }
    /* firstc[4] = 0; */
    /* ret = kstrtouint(startpos, 0, &tempdata); */
    /* 安全地截取前4个字符(包括"0x") */
    strncpy(temp_buf, firstc, 4);
    temp_buf[4] = '\0';  /* 确保null终止 */

    /* 解析截取的部分 */
    ret = kstrtouint(temp_buf, 0, &tempdata);
    if (ret) {
        LOG_ERR("param convert to int failed\n");
        goto exit_kfree;
    }
    ret = cs_press_iic_rw_test(tempdata);
    if (ret < 0) {
        LOG_ERR("iic_rw_test:err:%d\n", ret);
    } else {
        LOG_ERR("iic_rw_test:ok:%d\n", ret);
    }
exit_kfree:
    kfree(kbuf);
exit:
    return count;
}

/**
 * @brief      set_debug_mode
 * @param[in]  reg addr, debug mode
 * @retval     0: success, -1: fail
 */
int set_debug_mode(unsigned char addr, unsigned char data)
{
    int ret = 0;
    int len = 2;
    unsigned char reg_addr;
    unsigned char reg_data[2];

    reg_addr = addr;
    len = 1;
    reg_data[0] = data;
    ret |= cs_press_iic_write(reg_addr, reg_data, len);
    if (ret == 0) {
        LOG_DEBUG("reg = 0x%x, data = 0x%x, len = %d\n",
                  reg_addr, reg_data[0], len);
    }

    reg_addr = DEBUG_READY_REG;
    len = 1;
    reg_data[0] = 0; /* clear ready num */
    ret |= cs_press_iic_write(reg_addr, reg_data, len);
    if (ret == 0) {
        LOG_DEBUG("reg = 0x%x, data = 0x%x, len = %d\n",
                  reg_addr, reg_data[0], len);
    }
    return ret;
}

/**
 * @brief      get_debug_data_ready
 * @param[in]  reg addr
 * @retval     ready data num
 */
int get_debug_data_ready(unsigned char addr)
{
    int ret = 0;
    int len = 1;
    unsigned char reg_addr;
    unsigned char reg_data[1];

    reg_addr = addr;
    len = 1;
    reg_data[0] = 0;
    ret |= cs_press_iic_read(reg_addr, reg_data, len);
    if (ret == 0) {
        LOG_DEBUG("reg = 0x%x, data = 0x%x, len = %d\n", reg_addr, reg_data[0], len);
    } else {
        LOG_ERR("reg = 0x%x, data = 0x%x, len = %d, err\n", reg_addr, reg_data[0], len);
    }
    return (int)reg_data[0];
}

/**
 * @brief      get_debug_data
 * @param[in]  reg  len
 * @param[out] ready data
 * @retval     0: success, -1: fail
 */
int get_debug_data(unsigned char addr, unsigned char *data, int len)
{
    int ret = 0;
    unsigned char reg_addr;
    unsigned char *reg_data;
    int i;

    reg_data = (unsigned char *)kmalloc(len, GFP_KERNEL);
    if (NULL == reg_data) {
        LOG_ERR("kmalloc fails. line : %d\n", __LINE__);
        return -1;
    }
    memset(reg_data, 0, len);
    reg_addr = addr;
    reg_data[0] = 0;
    ret = cs_press_iic_read(reg_addr, reg_data, len);
    if (ret == 0) {
        LOG_DEBUG("reg = 0x%x, data = 0x%x, len = %d, err\n",
                  reg_addr, reg_data[0], len);
    }
    for (i = 0 ; i < len ; i++)
        data[i] = reg_data[i];

    if (NULL != reg_data) {
        kfree(reg_data);
    }
    return ret;
}

/**
 * @brief    check iic function
 * @param
 * @retval
 */
int cs_check_i2c(void)
{
    int retry = 3;
    unsigned char rbuf[2];
    unsigned char addr;
    int len = 0;

    addr = 0x03;
    len = 1;
    rbuf[0] = 0;
    rbuf[1] = 0;

    do {
        if (cs_press_iic_rw_test(0x67) >= 0)
            return 1;
        msleep(50);
        retry--;
        LOG_INFO("read fw ver fail!retry:%d\n", retry);
    } while (retry > 0);

    retry = 3;
    do {
        cs_press_reset_ic();
        msleep(300);
        if (cs_press_iic_rw_test(0x67) >= 0)
            return 1;
        retry--;
        LOG_INFO("reset fw fail!retry:%d\n", retry);
    } while (retry > 0);

    return -1;
}

/**
 * @brief    update function
 * @param
 * @retval
 */
static void update_work_func(struct work_struct *worker)
{
    int ret;
    ret = cs_press_init_update();
    if (ret < 0) {
        LOG_ERR("press init update err\n");
    } else {
        LOG_DEBUG("press init update ok\n");
    }

    cancel_delayed_work(&g_cs_press.update_worker);
}
/*
 * #ifdef I2C_CHECK_SCHEDULE
 *
 * static void i2c_check_func(struct work_struct *worker)
 * {
 *     int ret = 0;
 *     ret = cs_check_i2c();
 *     if (ret != -1) {
 *         schedule_delayed_work(&g_cs_press.i2c_check_worker, msecs_to_jiffies(CHECK_DELAY_TIME));
 *         LOG_ERR("i2c_check_func start, delay 20s.\n");
 *     }
 * }
 * #endif
 */

static ssize_t cs_proc_fw_file_update_write(struct file *file, const char __user *buf,
                                            size_t count, loff_t *offset)
{
    char *kbuf = NULL;
    int err = 0;

    kbuf = kzalloc(count, GFP_KERNEL);
    if (!kbuf) {
        goto exit;
    }
    if (copy_from_user(kbuf, buf, count)) {
        goto exit_kfree;
    }

    if (kbuf[0] == '2') {
        g_cs_press.update_type = FORCE_FILE_UPDATE;
    } else {
        g_cs_press.update_type = HIGH_VER_FILE_UPDATE;
    }
    err = fml_fw_update_by_file();
    if (err == 0)
        LOG_DEBUG("pass!\n");
    else
        LOG_ERR("%d,failed!\n", err);

exit_kfree:
    kfree(kbuf);
exit:
    return count;
}

static int cs_read_boot_version_show(struct seq_file *m, void *v)
{
    char result = 0;
    unsigned char boot_ver_buf[4];

    result = cs_read_boot_version(boot_ver_buf);
    if (result == 0) {
        seq_printf(m, "%02X %02X %02X %02X\n", boot_ver_buf[0], boot_ver_buf[1],
                   boot_ver_buf[2], boot_ver_buf[3]);
    } else {
        seq_printf(m, "ERR\n");
    }
    return 0;
}

static int cs_proc_read_boot_version_open(struct inode *inode, struct file *filp)
{
    return single_open(filp, cs_read_boot_version_show, NULL);
}
#if 1
/**
 * @brief  cs_static_register_fw_version
 * @param  fw_version:
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_fw_version(unsigned char *fw_version)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    ret |= cs_press_iic_read(AP_VERSION_REG, read_temp, AP_VERISON_NUM);  /* FW Version */
    if (ret == 0) {
        for (i = 0; i < AP_VERISON_NUM; i++) {
            fw_version[i] = read_temp[i];
        }
        /*
         * printf("fw_ver: %d %d %d %d\n", fw_version[0], fw_version[1],
         *         fw_version[2], fw_version[3]);
         */
    } else {
        /* printf("read fw info err\n"); */
    }
    return ret;
}
/**
 * @brief  cs_static_register_adc_to_uV_factor
 * @param  adc_to_uV_factor: The unit is 10000uV
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_adc_to_uV_factor(long *adc_to_uV_factor)
{
    char ret = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* adc_to_uV_factor */
    ret |= cs_press_iic_read(AP_ADC_TO_UV_FACTOR_REG, read_temp, AP_ADC_TO_UV_NUM);
    if (ret == 0) {
        *adc_to_uV_factor = ((long)(read_temp[0] & 0xff) | (long)((read_temp[1]<<8) & 0xff00) |
		            (long)((read_temp[2]<<16) & 0xff0000));
        /* 系数除以10000建议放在上位机做 当前adc_to_uV_factor的单位为10000uV */
        /* printf("fw_adc_to_uV_factor: %ld *10000uV\n", *adc_to_uV_factor); */
    } else {
        /* printf("read fw adc to uV factor err\n"); */
    }

    return ret;
}
/**
 * @brief  cs_static_register_dac_to_uV_factor
 * @param  dac_to_uV_factor:
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_dac_to_uV_factor(short *dac_to_uV_factor)
{
    char ret = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* dac_to_uV_factor */
    ret |= cs_press_iic_read(AP_DAC_TO_UV_FACTOR_REG, read_temp, AP_DAC_TO_UV_NUM);
    if (ret == 0) {
        *dac_to_uV_factor = ((short)(read_temp[0] & 0xff) | (short)((read_temp[1]<<8) & 0xff00));
        /* printf("fw_dac_to_uV_factor: %d \n", *dac_to_uV_factor); */
    } else {
        /* printf("read fw dac to uV factor err\n"); */
    }

    return ret;
}
/**
 * @brief  cs_static_register_sensor_offset
 * @param  sensor_offset:
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_sensor_offset(short *sensor_offset)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    short dac_to_uV_factor = 0;

    /* dac_to_uV_factor */
    ret |= cs_press_iic_read(AP_DAC_TO_UV_FACTOR_REG, read_temp, AP_DAC_TO_UV_NUM);
    if (ret == 0) {
        dac_to_uV_factor = ((short)(read_temp[0] & 0xff) | (short)((read_temp[1]<<8) & 0xff00));
        /* printf("fw_dac_to_uV_factor: %d \n", dac_to_uV_factor); */
    } else {
        /* printf("read fw dac to uV factor err\n"); */
    }
    /* sensor_offset(mV) */
    ret |= cs_press_iic_read(AP_SENSOR_OFFSET_REG, read_temp, 2*AFE_USE_CH);
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            sensor_offset[i] = ((short)(read_temp[i*2] & 0xff) |
	    	               (short)((read_temp[i*2+1]<<8) & 0xff00));
            sensor_offset[i] = sensor_offset[i] * dac_to_uV_factor / 1000;
            /* printf("fw_sensor_offset[%d]: %d mV\n", i, sensor_offset[i]); */
        }
    } else {
        /* printf("read fw sensor offset err\n"); */
    }

    return ret;
}
/**
 * @brief  cs_static_register_calibration_factor
 * @param  calibration_factor:
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_calibration_factor(short *calibration_factor)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* calibration_factor*1000 */
    ret |= cs_press_iic_read(AP_CALIBRATION_FACTOR_REG, read_temp, 2*AFE_USE_CH);
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            calibration_factor[i] = ((short)(read_temp[i*2] & 0xff) |
	    	                    (short)((read_temp[i*2+1]<<8) & 0xff00));
            /* printf("fw_calibration_factor[%d]: %d \n", i, calibration_factor[i]); */
        }
    } else {
        /* printf("read fw calibration factor err\n"); */
    }

    return ret;
}
/**
 * @brief  cs_static_register_temperature_value
 * @param  static_temperature:
 * Word[0]数据/ 10.0为温度
 * Word[1]为温度原始ADC
 * Word[2:3]/1000为温补系数ctk
 * Word[4:5]/1000为温补系数ctb
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_temperature_value(CS_STATIC_TEMPERATURE *static_temperature)
{
    char ret = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* calibration_factor*1000 */
    ret |= cs_press_iic_read(AP_TEMPERATURE_FACTOR_REG, read_temp, AP_TEMPERATURE_FACTOR_NUM);
    if (ret == 0) {
        static_temperature->temperature = ((short)(read_temp[0] & 0xff) |
		                          (short)((read_temp[1]<<8) & 0xff00));
        static_temperature->temperature_adc = ((short)(read_temp[2] & 0xff) |
		                              (short)((read_temp[3]<<8) & 0xff00));
        static_temperature->temperature_ctk[0] = ((short)(read_temp[4] & 0xff) |
		                                 (short)((read_temp[5]<<8) & 0xff00));
        static_temperature->temperature_ctk[1] = ((short)(read_temp[6] & 0xff) |
		                                 (short)((read_temp[7]<<8) & 0xff00));
        static_temperature->temperature_ctb[0] = ((short)(read_temp[8] & 0xff) |
		                                 (short)((read_temp[9]<<8) & 0xff00));
        static_temperature->temperature_ctb[1] = ((short)(read_temp[10] & 0xff) |
		                                 (short)((read_temp[11]<<8) & 0xff00));

        /*
         * printf("temperature:%d*10, adc:%d, ctk[0]:%d, ctk[1]:%d, ctb[0]:%d, ctb[1]:%d\n",
         * static_temperature->temperature, static_temperature->temperature,
         * static_temperature->temperature_adc, static_temperature->temperature_adc,
         * static_temperature->temperature_ctk[0],static_temperature->temperature_ctk[1],
         * static_temperature->temperature_ctb[0], static_temperature->temperature_ctb[1]);
         */
    } else {
        /* printf("read fw temperature value err\n"); */
    }

    return ret;
}
/**
 * @brief  cal_check_sum
 * @param  data: data to check
 *         len: the lenth of data
 * @retval value of checksum
 */
static signed short int cal_check_sum(unsigned char *data, unsigned char len)
{
    signed short int sum = 0;

    while (len > 0) {
        sum += *data++;
        sum += (unsigned int)(*data++) << 8;
        len -= 2;
    }

    return (0-sum);
}
/**
 * @brief  cs_dynamic_register_sensor_detection
 * @param  void
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_register_sensor_detection(signed short int *word_temp)
{
    char result = 0;
    int i = 0;
    unsigned char ready_num = 0;
    unsigned char count = 0;
    unsigned char num = 0;
    signed short int checksum = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};

    cs_press_wakeup_iic();
    /* clear debug mode */
    if (cs_press_clean_debugmode() != 0) {
        result = -2;
        LOG_ERR("clean_debugmode fail\n");
    }
    /* set debug mode */
    if (cs_press_set_debugmode(0xA4) != 0) {
        result = -2;
        LOG_ERR("set_debugmode 0xA4 fail\n");
    }

    for (i = 0; i < 30; i++) {
        ready_num = cs_press_get_debugready();
        if (ready_num >= 2) {
            cs_press_read_debugdata(rw_buf, ready_num); /* read detection result */
            cs_press_set_debugready(0);

            checksum = 0;
            checksum = cal_check_sum(rw_buf, ready_num-2);  /* 计算校验和 */
            if (checksum == (signed short int)(((rw_buf[ready_num-1]<<8)&0xff00) |
	    	             rw_buf[ready_num-2])) {
                /* checksum校验成功 */
                for (count = 0; count < ready_num/2; count++) {
                    word_temp[count] = (signed short int)((rw_buf[2*count+0] & 0xff) |
		    	               ((rw_buf[2*count+1]<<8) & 0xff00));
                }
            } else {
                /* checksum校验失败 */
                result = -2;
                LOG_ERR("checksum check fail\n");
            }
            /* printf("detection param = 0x%x\r\n",word_temp[0]); */

            for (num = 0; num < AFE_USE_CH; num++) {
                if ((word_temp[0] & (1<<num)) == ON_DETECTION) {
                    /* printf("sensor[%d] detection on, test pass\n", num); */
                } else {
                    result = -3;
                    /* printf("sensor[%d] detection off, test fail\n", num); */
                }
            }
            break;
        }
        cs_press_delay_ms(12);

        if (i >= 29) {
            result = -2;
            LOG_ERR("ready num read timeout\n");
        }
    }

    cs_press_clean_debugmode(); /* clear debug mode */

    return result;
}
/**
 * @brief  cs_static_register_enter_inner
 * @param  void
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_enter_inner(void)
{
    char result = 0;
    int i = 0;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    cs_press_wakeup_iic();

    /* enter inner */
    temp_data_w[0] = 0x40;
    temp_data_w[1] = 0xC0;
    temp_data_r[0] = 0xFF;
    temp_data_r[1] = 0xFF;
    /* enter inner command */
    if (cs_press_iic_write(0x02, temp_data_w, 2) == 0) {
        for (i = 0; i < 30; i++) {
            cs_press_iic_read(0x02, temp_data_r, 2);
            if ((temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
                /* printf("enter inner success\n"); */
                break;
            }
            cs_press_delay_ms(20);

            if (i >= 29) {
                result = -1;
                /* printf("enter inner read timeout\n"); */
            }
        }
    } else {
        result = -2;
        /* printf("enter inner write fail\n"); */
    }

    return result;
}
/**
 * @brief  cs_static_register_exit_inner
 * @param  void
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_exit_inner(void)
{
    char result = 0;
    int i = 0;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    cs_press_wakeup_iic();

    /* exit inner */
    temp_data_w[0] = 0x41;
    temp_data_w[1] = 0xBF;
    temp_data_r[0] = 0xFF;
    temp_data_r[1] = 0xFF;
    /* exit inner command */
    if (cs_press_iic_write(0x02, temp_data_w, 2) == 0) {
        for (i = 0; i < 30; i++) {
            cs_press_iic_read(0x02, temp_data_r, 2);
            if ((temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
                /* printf("exit inner success\n"); */
                break;
            }
            cs_press_delay_ms(20);

            if (i >= 29) {
                result = -4;
                /* printf("exit inner read timeout\n"); */
            }
        }
    } else {
        result = -2;
        /* printf("exit inner write fail\n"); */
    }

    return result;
}
/**
 * @brief  cs_static_register_enter_factor
 * @param  void
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_enter_factor(void)
{
    char result = 0;
    int i = 0;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    cs_press_wakeup_iic();

    /* enter factor */
    temp_data_w[0] = 0x12;
    temp_data_w[1] = 0xee;
    temp_data_r[0] = 0xFF;
    temp_data_r[1] = 0xFF;
    /* enter factor command */
    if (cs_press_iic_write(0x02, temp_data_w, 2) == 0) {
        for (i = 0; i < 30; i++) {
            cs_press_iic_read(0x02, temp_data_r, 2);
            if ((temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
                /* printf("enter factor success\n"); */
                break;
            }
            cs_press_delay_ms(20);

            if (i >= 29) {
                result = -1;
                /* printf("enter factor read timeout\n"); */
            }
        }
    } else {
        result = -2;
        /* printf("enter factor write fail\n"); */
    }

    return result;
}
/**
 * @brief  cs_static_register_exit_factor
 * @param  void
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_exit_factor(void)
{
    char result = 0;
    int i = 0;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    cs_press_wakeup_iic();

    /* exit factor */
    temp_data_w[0] = 0x13;
    temp_data_w[1] = 0xed;
    temp_data_r[0] = 0xFF;
    temp_data_r[1] = 0xFF;
    /* exit factor command */
    if (cs_press_iic_write(0x02, temp_data_w, 2) == 0) {
        for (i = 0; i < 30; i++) {
            cs_press_iic_read(0x02, temp_data_r, 2);
            if ((temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
                /* printf("exit factor success\n"); */
                break;
            }
            cs_press_delay_ms(20);

            if (i >= 29) {
                result = -4;
                /* printf("exit factor read timeout\n"); */
            }
        }
    } else {
        result = -2;
        /* printf("exit factor write fail\n"); */
    }

    return result;
}
/**
 * @brief  cs_dynamic_register_write_calibration_factor
 * @param  calibration_factor
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_register_write_calibration_factor(long *calibration_factor)
{
    char result = 0;
    int i = 0;
    unsigned char ready_num = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};
    signed short int checksum = 0;
    unsigned char write_temp[4*AFE_USE_CH + 2] = {0};

    /* write calibration factor */
    for (i = 0; i < AFE_USE_CH; i++) {
        write_temp[4*i + 0] = calibration_factor[i];
        write_temp[4*i + 1] = (calibration_factor[i] & 0xff00) >> 8;
        write_temp[4*i + 2] = (calibration_factor[i] & 0xff0000) >> 16;
        write_temp[4*i + 3] = (calibration_factor[i] & 0xff000000) >> 24;
    }
    checksum = cal_check_sum(write_temp, 4*AFE_USE_CH);
    write_temp[4*AFE_USE_CH] = checksum;
    write_temp[4*AFE_USE_CH + 1] = (checksum & 0xff00) >> 8;

    cs_press_wakeup_iic();

    if (cs_press_set_debugmode(0x30) != 0) {
        result = -2;
        LOG_ERR("set_debugmode 0x30 fail\n");
    }

    if (cs_press_write_debugdata(write_temp, 4*AFE_USE_CH + 2) != 0) {
        result = -2;
        LOG_ERR("set_debugdata fail\n");
    }
    if (cs_press_set_debugready(4*AFE_USE_CH + 2) != 0) {
        result = -2;
        LOG_ERR("set_debugready fail\n");
    }

    for (i = 0; i < 30; i++) {
        ready_num = cs_press_get_debugready();
        if (ready_num == 1) {
            break;
        }

        cs_press_delay_ms(12);

        if (i >= 29) {
            result = -2;
            LOG_ERR("ready num read timeout\n");
        }
    }

    if (cs_press_read_debugdata(rw_buf, 1) == 0) {
        if (rw_buf[0] == 1) {
            LOG_DEBUG("write calibration factor success\n");
        } else {
            result = -2;
            LOG_ERR("write calibration factor fail, ret:%d\n", result);
        }
    } else {
        result = -2;
        LOG_ERR("get_debugdata fail\n");
    }

    if (cs_press_clean_debugmode() != 0) {
        result = -2;
        LOG_ERR("clean_debugmode fail\n");
    }

    return result;
}
/**
 * @brief  cs_dynamic_register_read_calibration_factor
 * @param  calibration_factor
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_register_read_calibration_factor(long *calibration_factor)
{
    char result = 0;
    int i = 0;
    unsigned char count;
    unsigned char ready_num = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};
    signed short int checksum = 0;

    /* read calibration factor */
    cs_press_wakeup_iic();

    if (cs_press_clean_debugmode() != 0) {
        result = -2;
        LOG_ERR("clean_debugmode fail\n");
    }

    if (cs_press_set_debugmode(0x31) != 0) {
        result = -2;
        LOG_ERR("set_debugmode 0x31 fail\n");
    }

    for (i = 0; i < 30; i++) {
        ready_num = cs_press_get_debugready();
        if (ready_num >= 2) {
            cs_press_read_debugdata(rw_buf, ready_num); /* read calibration_factor */
            cs_press_set_debugready(0);

            checksum = 0;
            checksum = cal_check_sum(rw_buf, ready_num-2);
            if (checksum == (signed short int)(((rw_buf[ready_num-1]<<8)&0xff00) |
	    	             rw_buf[ready_num-2])) {
                /* checksum校验成功 */
                for (count = 0; count < (ready_num-2)/4; count++) {
                    calibration_factor[count] = ((long)(rw_buf[4*count+0] & 0xff) |
                    		    	        (long)((rw_buf[4*count+1]<<8) & 0xff00) |
                                                (long)((rw_buf[4*count+2]<<16) & 0xff0000) |
                                                (long)((rw_buf[4*count+3]<<24) & 0xff000000));
                    LOG_DEBUG("calibration_factor[%d]:%ld\r\n", count, calibration_factor[count]);
                }
            } else {
                /* checksum校验失败 */
                result = -2;
                LOG_ERR("checksum check fail\n");
            }
            break;
        }
        cs_press_delay_ms(12);

        if (i >= 29) {
            result = -2;
            LOG_ERR("ready num read timeout\n");
        }
    }

    cs_press_clean_debugmode(); /* clear debug mode */

    return result;
}

/**
  * @brief  cs_dynamic_register_write_calibration_template
  * @param  calibration_template
  * @retval 0:success, -1: fail
  */
char cs_dynamic_register_write_calibration_template(unsigned char *calibration_template)
{
    char result = 0;
    int i = 0;
    unsigned char ready_num = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};
 
    /*write calibration template*/

    cs_press_wakeup_iic();

    if(cs_press_set_debugmode(0x38) != 0) //set debug mode
    {
        result = -2;
        // printf("set_debugmode 0x38 fail\n");
    }
    if(cs_press_write_debugdata(calibration_template, AP_CAL_TEMPLATE_BYTE_NUM) != 0) //set debug data
    {
        result = -2;
        // printf("set_debugdata fail\n");
    }
    if(cs_press_set_debugready(AP_CAL_TEMPLATE_BYTE_NUM) != 0) //set debug ready
    {
        result = -2;
        // printf("set_debugready fail\n");
    }
    
    for(i = 0; i < 30; i++)
    {
        ready_num = cs_press_get_debugready();
        if(ready_num == 1)
        {
            break;
        }
        
        cs_press_delay_ms(12);
        
        if(i >= 29)
        {
            result = -2;
            // printf("ready num read timeout\n");
        }
    }
    
    if(cs_press_read_debugdata(rw_buf, 1) == 0) //get debug data
    {
        if(rw_buf[0] == 1)
        {
            // printf("write calibration template success\n");
            
        }else{
            result = -2;
            // printf("write calibration template fail, ret:%d\n", result);
        }
    }else{
        result = -2;
        // printf("get_debugdata fail\n");
    }
    
    if(cs_press_clean_debugmode() != 0)//clear debug mode
    {
        result = -2;
        // printf("clean_debugmode fail\n");
    }
    
    return result;
}
/**
  * @brief  cs_dynamic_register_read_calibration_template
  * @param  calibration_template: template of the calibration data
            data_no:the number of the packet
  * @retval 0:success, -1: fail
  */
char cs_dynamic_register_read_calibration_template(unsigned char *calibration_template, unsigned char data_no, unsigned char debug_mode)
{
    char result = 0;
    int i = 0;
    unsigned char ready_num = 0;
    unsigned char count = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};
    signed short int checksum = 0;
    unsigned char write_temp = 0;
    
    /*read calibration template*/

    cs_press_wakeup_iic();

    if(cs_press_clean_debugmode() != 0)//clear debug mode
    {
        result = -2;
        // printf("clean_debugmode fail\n");
    }
    if(cs_press_write_debugdata(&data_no, 1) != 0) //set debug data
    {
        result = -2;
        // printf("set_debugdata %d fail\n",data_no);
    }
    if(cs_press_set_debugready(0x01) != 0) //set debug ready
    {
        result = -2;
        // printf("set_debugready fail\n");
    }
    write_temp = debug_mode;
    if(cs_press_iic_write(DEBUG_MODE_REG, &write_temp, 1) != 0) //set debug mode   
    {
        result = -2;
        // printf("set_debugmode 0x39 fail\n");
    }
    
    for(i = 0; i < 30; i++)
    {
        ready_num = cs_press_get_debugready();
        if(ready_num == AP_CAL_TEMPLATE_BYTE_NUM)//确保读到n=固定值
        {
            cs_press_read_debugdata(rw_buf, ready_num);//read calibration_factor
            cs_press_set_debugready(0);
            
            checksum = 0;
            checksum = cal_check_sum(rw_buf,ready_num-2);  //计算校验和
            if(checksum == (signed short int)(((rw_buf[ready_num-1]<<8)&0xff00)|rw_buf[ready_num-2]))
            {
                /* checksum校验成功 */
                for(count=0;count<ready_num;count++)
                {
                    calibration_template[count] = rw_buf[count];
                    // printf("calibration_template[%d]:%d\r\n", count, calibration_template[count]);
                }
            }
            else
            {
                /* checksum校验失败 */
                result = -2;
                // printf("checksum check fail\n");
            }

            break;
        }
        cs_press_delay_ms(12);
        
        if(i >= 29)
        {
            result = -2;
            // printf("ready num read timeout\n");
        }
    }
    
    cs_press_clean_debugmode();//clear debug mode 
    
    return result;
}

/**
 * @brief  cs_dynamic_register_write_cap_calibration_factor
 * @param  calibration_factor
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_register_write_cap_calibration_factor(long *calibration_factor, unsigned char mode_num)
{
    char result = 0;
    int i = 0;
    unsigned char ready_num = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};
    signed short int checksum = 0;
    unsigned char write_temp[4*CAP_USE_CH + 2] = {0};

    if((mode_num != 0x32) && (mode_num != 0x34))
    {
        LOG_ERR("input debugmode fail, mode num:%d\n", mode_num);
        return -3;
    }

    /* write calibration factor */
    for (i = 0; i < CAP_USE_CH; i++) {
        write_temp[4*i + 0] = calibration_factor[i];
        write_temp[4*i + 1] = (calibration_factor[i] & 0xff00) >> 8;
        write_temp[4*i + 2] = (calibration_factor[i] & 0xff0000) >> 16;
        write_temp[4*i + 3] = (calibration_factor[i] & 0xff000000) >> 24;
    }
    checksum = cal_check_sum(write_temp, 4*CAP_USE_CH);
    write_temp[4*CAP_USE_CH] = checksum;
    write_temp[4*CAP_USE_CH + 1] = (checksum & 0xff00) >> 8;

    cs_press_wakeup_iic();

    if (cs_press_set_debugmode(mode_num) != 0) {
        result = -2;
        LOG_ERR("set_debugmode %d fail\n", mode_num);
    }

    if (cs_press_write_debugdata(write_temp, 4*CAP_USE_CH + 2) != 0) {
        result = -2;
        LOG_ERR("set_debugdata fail\n");
    }
    if (cs_press_set_debugready(4*CAP_USE_CH + 2) != 0) {
        result = -2;
        LOG_ERR("set_debugready fail\n");
    }

    for (i = 0; i < 30; i++) {
        ready_num = cs_press_get_debugready();
        if (ready_num == 1) {
            break;
        }

        cs_press_delay_ms(12);

        if (i >= 29) {
            result = -2;
            LOG_ERR("ready num read timeout\n");
        }
    }

    if (cs_press_read_debugdata(rw_buf, 1) == 0) {
        if (rw_buf[0] == 1) {
            LOG_DEBUG("write cap calibration factor success\n");
        } else {
            result = -2;
            LOG_ERR("write cap calibration factor fail, ret:%d\n", result);
        }
    } else {
        result = -2;
        LOG_ERR("get_debugdata fail\n");
    }

    if (cs_press_clean_debugmode() != 0) {
        result = -2;
        LOG_ERR("clean_debugmode fail\n");
    }

    return result;
}
/**
 * @brief  cs_dynamic_register_read_cap_calibration_factor
 * @param  calibration_factor
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_register_read_cap_calibration_factor(long *calibration_factor, unsigned char mode_num)
{
    char result = 0;
    int i = 0;
    unsigned char count;
    unsigned char ready_num = 0;
    unsigned char rw_buf[FW_ONE_BLOCK_LENGTH_R] = {0};
    signed short int checksum = 0;

    if((mode_num != 0x33) && (mode_num != 0x35))
    {
        LOG_ERR("input debugmode fail, mode num:%d\n", mode_num);
        return -3;
    }

    /* read calibration factor */
    cs_press_wakeup_iic();

    if (cs_press_clean_debugmode() != 0) {
        result = -2;
        LOG_ERR("clean_debugmode fail\n");
    }

    if (cs_press_set_debugmode(mode_num) != 0) {
        result = -2;
        LOG_ERR("set_debugmode %d fail\n", mode_num);
    }

    for (i = 0; i < 30; i++) {
        ready_num = cs_press_get_debugready();
        if (ready_num >= 2) {
            cs_press_read_debugdata(rw_buf, ready_num); /* read calibration_factor */
            cs_press_set_debugready(0);

            checksum = 0;
            checksum = cal_check_sum(rw_buf, ready_num-2);
            if (checksum == (signed short int)(((rw_buf[ready_num-1]<<8)&0xff00) |
	    	             rw_buf[ready_num-2])) {
                /* checksum校验成功 */
                for (count = 0; count < (ready_num-2)/4; count++) {
                    calibration_factor[count] = ((long)(rw_buf[4*count+0] & 0xff) |
                    		    	        (long)((rw_buf[4*count+1]<<8) & 0xff00) |
                                                (long)((rw_buf[4*count+2]<<16) & 0xff0000) |
                                                (long)((rw_buf[4*count+3]<<24) & 0xff000000));
                    LOG_DEBUG("cap_calibration_factor[%d]:%ld\r\n", count, calibration_factor[count]);
                }
            } else {
                /* checksum校验失败 */
                result = -2;
                LOG_ERR("checksum check fail\n");
            }
            break;
        }
        cs_press_delay_ms(12);

        if (i >= 29) {
            result = -2;
            LOG_ERR("ready num read timeout\n");
        }
    }

    cs_press_clean_debugmode(); /* clear debug mode */

    return result;
}

/* 读取事件交互信息start */
static driver_state_e event_state_driver = E_STATE_DRIVER_START;
/**
 * @brief  cs_dynamic_register_interface_function_read
 * @param  debugmode_register: value of the register mode setting
 *         dynamic_register_data: value of the dynamic register
 * @retval 0:success, Non-0: fail
 */
static char cs_dynamic_register_interface_function_read(unsigned char debugmode_register,
                                                       short *dynamic_register_data)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    char dynamic_data_out[500] = {0};
    int pln = 0;

    switch (event_state_driver) {
    case E_STATE_DRIVER_START:
        cs_press_wakeup_iic();

        ret = cs_press_iic_write(0xf6, &debugmode_register, 1);
        if (ret != 0) {
            LOG_ERR("iic write 0xf6 error...\r\n");
            return -1;
        }
        temp_data = 0;
        ret = cs_press_iic_write(0xf7, &temp_data, 1);
        if (ret != 0) {
            LOG_ERR("iic write 0xf7 error...\r\n");
            return -1;
        }

        event_state_driver = E_STATE_DRIVER_LOOP;
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
        fallthrough;
    case E_STATE_DRIVER_LOOP:
        ret = cs_press_iic_read(0xf7, &byte_num, 1);
        if (ret != 0) {
            event_state_driver = E_STATE_DRIVER_START;
            LOG_ERR("iic read 0xf7 error...\r\n");
            return -1;
        } else {
            if (byte_num >= 2) {
                ret = cs_press_iic_read(0xf8, read_temp, byte_num);
                if (ret != 0) {
                    event_state_driver = E_STATE_DRIVER_START;
                    LOG_ERR("iic read error...\r\n");
                    return -1;
                }

                checksum = cal_check_sum(read_temp, byte_num-2);
                if (checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) |
    	    	                 read_temp[byte_num-2])) {
                    temp_data = 0;
                    cs_press_iic_write(0xf7, &temp_data, 1);

                    for (i = 0; i < (byte_num-2)/2; i++) {
                        dynamic_register_data[i] = ((short)(read_temp[2*i+0] & 0xff) |
    		    	                           (short)((read_temp[2*i+1]<<8) & 0xff00));
                        pln += sprintf(dynamic_data_out+pln, "%d,", dynamic_register_data[i]);
                    }
                    printk("%s\r\n", dynamic_data_out);
                } else {
                    event_state_driver = E_STATE_DRIVER_START;
                    LOG_ERR("check error...\r\n");
                    return -1;
                }
            } else {
                /* LOG_ERR("data not readay...\r\n"); */
                return -1;
            }
        }
        break;
    default:
        return -1;
        break;
    }

    return 0;
}
/**
 * @brief  cs_dynamic_event_interaction_polling_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_event_interaction_polling_read(unsigned int lenth)
{
    char ret = 0;
    unsigned int i = 0;
    short event_data[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;

    for (i = 0; i < lenth; i++) {
        ret = cs_dynamic_register_interface_function_read(0x24, event_data);
        cs_press_delay_ms(10);
    }

    event_state_driver = E_STATE_DRIVER_START;
    cs_press_iic_write(0xf6, &temp_data, 1);
    cs_press_iic_write(0xf7, &temp_data, 1);

    return ret;
}
/**
 * @brief  cs_static_register_event_interaction_interrupt_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_event_interaction_interrupt_read(unsigned int lenth)
{
    char ret = 0;
    unsigned int i, num;
    unsigned char read_temp[STATIC_EVENT_BYTE_NUM] = {0};
    short event_data[(STATIC_EVENT_BYTE_NUM-2)/2] = {0};
    signed short int checksum = 0;
    char event_data_out[500] = {0};
    int pln = 0;

    for (i = 0; i < lenth; i++) {
    	/* event interaction */
        ret = cs_press_iic_read(AP_STATIC_EVENT_REG, read_temp, STATIC_EVENT_BYTE_NUM);
        if (ret == 0) {
            checksum = cal_check_sum(read_temp, STATIC_EVENT_BYTE_NUM-2);
            if (checksum == (signed short int)(((read_temp[STATIC_EVENT_BYTE_NUM-1]<<8)&0xff00) |
	    	read_temp[STATIC_EVENT_BYTE_NUM-2])) {
                for (num = 0; num < (STATIC_EVENT_BYTE_NUM-2)/2; num++) {
                    event_data[num] = ((short)(read_temp[2*num+0] & 0xff) |
		    	(short)((read_temp[2*num+1]<<8) & 0xff00));
                    pln += sprintf(event_data_out+pln, "%d,", event_data[num]);
                }
                printk("%s\r\n", event_data_out);
            } else {
                LOG_ERR("check error...\r\n");
            }
        } else {
            LOG_ERR("IIC read err\n");
        }

        cs_press_delay_ms(10);
    }

    return ret;
}
/* 读取事件交互信息over */

/**
 * @brief  cs_command_switch_key_mode
 * @param  mode:
 *         日常模式		0x00
 *         提示模式		0x01
 *         相机模式		0x02
 *         休眠模式		0x04
 * @retval 0:success, -1: fail
 */
char cs_command_switch_key_mode(unsigned char mode)
{
    char ret = 0;
    unsigned char retry = RETRY_NUM;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    /* 有拓展其他模式需要同步更新 */
    if ((mode != 0x00) && (mode != 0x01) && (mode != 0x02) && (mode != 0x04)) {
        LOG_ERR("mode param error...\r\n");
        return -1;
    }

    cs_press_wakeup_iic();

    temp_data_w[0] = mode;
    cs_press_iic_write(AP_KEY_MODE_REG, temp_data_w, 1);  /* 写入场景模式 */

    temp_data_w[0] = 0x55;
    temp_data_w[1] = 0xAB;

    cs_press_iic_write(0x01, temp_data_w, 2); /* 写入生效 */
    cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

    do {
        ret = cs_press_iic_read(0x01, temp_data_r, 2);
        if ((ret == 0) && (temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
            LOG_DEBUG("write enable\n");
        } else {
            ret = -1;
            LOG_ERR("write no ready\n");
        }
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    temp_data_r[0] = 0xFF;
    ret = cs_press_iic_read(AP_KEY_MODE_REG, temp_data_r, 1); /* 测试是否写入成功 */
    if ((ret == 0) && (temp_data_r[0] == mode)) {
        LOG_DEBUG("switch key mode success\n");
    } else {
        ret = -1;
        LOG_ERR("switch key mode err\n");
    }

    return ret;
}

/**
 * @brief  cs_command_switch_period
 * @param  mode:
 *  模式1：10hz和100hz自动切换(IDLE自动切换至10Hz,按压自动切换至100hz)
 *  模式2：固定100hz；
 *  模式3：固定10hz；
 *  模式4：固定1Hz；
 *  模式5：固定1Hz，固件静默不采样不报事件。
 * @retval 0:success, -1: fail
 */
char cs_command_switch_period(unsigned char mode)
{
    char ret = 0;
    unsigned char retry = RETRY_NUM;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    /* 有拓展其他模式需要同步更新 */
    if ((mode != 0x01) && (mode != 0x02) && (mode != 0x03) && (mode != 0x04) && (mode != 0x05)) {
        LOG_ERR("mode param error...\r\n");
        return -1;
    }

    cs_press_wakeup_iic();

    temp_data_w[0] = mode;
    cs_press_iic_write(AP_PERIOD_MODE_REG, temp_data_w, 1); /* 写入固件周期 */

    temp_data_w[0] = 0x56;
    temp_data_w[1] = 0xAA;

    cs_press_iic_write(0x01, temp_data_w, 2); /* 写入生效 */
    cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

    do {
        ret = cs_press_iic_read(0x01, temp_data_r, 2);
        if ((ret == 0) && (temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
            LOG_DEBUG("write enable\n");
        } else {
            ret = -1;
            LOG_ERR("write no ready\n");
        }
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    temp_data_r[0] = 0xFF;
    ret = cs_press_iic_read(AP_PERIOD_MODE_REG, temp_data_r, 1); /* 测试是否写入成功 */
    if ((ret == 0) && (temp_data_r[0] == mode)) {
        LOG_DEBUG("switch period success\n");
    } else {
        ret = -1;
        LOG_ERR("switch period mode err\n");
    }

    return ret;
}

/**
 * @brief  cs_command_config_algorithm_parameter
 * @param  config_param:
 * @retval 0:success, -1: fail
 */
char cs_command_config_algorithm_parameter(unsigned char *config_param)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char retry = RETRY_NUM;
    unsigned char temp_data_w[ALGORITHM_PARAMETER_BYTE_NUM] = {0};
    unsigned char temp_data_r[ALGORITHM_PARAMETER_BYTE_NUM] = {0xFF, 0xFF};
    unsigned char byte_num = ALGORITHM_PARAMETER_BYTE_NUM;
    unsigned char check_flag = 0; /* 测试标记 */

    cs_press_wakeup_iic();

    for (i = 0; i < byte_num; i++) {
        temp_data_w[i] = config_param[i];
    }
    /* 写入算法配置参数 */
    cs_press_iic_write(AP_ALGORITHM_PARAMETER_CONFIG_REG, temp_data_w, byte_num);

    temp_data_w[0] = 0x5E;
    temp_data_w[1] = 0xA2;
    cs_press_iic_write(0x01, temp_data_w, 2);   /* 写入生效 */
    cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

    do {
        ret = cs_press_iic_read(0x01, temp_data_r, 2);
        if ((ret == 0) && (temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
            LOG_DEBUG("write enable\n");
        } else {
            ret = -1;
            LOG_DEBUG("write no ready\n");
        }
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    /* 清空读取BUFF */
    for (i = 0; i < byte_num; i++) {
        temp_data_r[i] = 0xFF;
    }
    /* 测试是否写入成功 */
    ret = cs_press_iic_read(AP_ALGORITHM_PARAMETER_CONFIG_REG, temp_data_r, byte_num);

    for (i = 0; i < byte_num; i++) {
        if (temp_data_r[i] != config_param[i]) {
            check_flag = 1; /* 存在一个不同  测试flag置1 */
        }
    }

    if ((ret == 0) && (check_flag == 0)) {
        LOG_DEBUG("config algorithm parameter success\n");
    } else {
        ret = -1;
        LOG_ERR("config algorithm parameter err\n");
    }

    return ret;
}
/**
 * @brief  cs_static_register_cpuid_pdid
 * @param  cpuid, pdid
 * @retval 0:success, -1: fail
 */
char cs_static_register_cpuid_pdid(unsigned char *cpuid, unsigned char *pdid)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* ID */
    ret |= cs_press_iic_read(AP_CPUID_PDID_REG, read_temp, (AP_CPUID_BYTE_NUM+AP_PDID_BYTE_NUM));
    if (ret == 0) {
        for (i = 0; i < AP_CPUID_BYTE_NUM; i++) {
            cpuid[i] = read_temp[i];
        }
        /* printf("cpuid(hex): %x %x %x %x\n", cpuid[0], cpuid[1], cpuid[2], cpuid[3]); */

        for (i = AP_CPUID_BYTE_NUM; i < AP_CPUID_BYTE_NUM+AP_PDID_BYTE_NUM; i++) {
            pdid[i-AP_CPUID_BYTE_NUM] = read_temp[i];
        }
        /* printf("pdid(hex): %x %x %x %x\n", pdid[0], pdid[1], pdid[2], pdid[3]); */
    } else {
        /* printf("read id err\n"); */
    }
    return ret;
}
/**
 * @brief  cs_static_register_chipmodel
 * @param  chipmodel
 * @retval 0:success, -1: fail
 */
char cs_static_register_chipmodel(unsigned char *chipmodel)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* chip model */
    ret |= cs_press_iic_read(AP_CHIP_MODEL_REG, read_temp, AP_CHIP_MODEL_BYTE_NUM);
    if (ret == 0) {
        for (i = 0; i < AP_CHIP_MODEL_BYTE_NUM; i++) {
            chipmodel[i] = read_temp[i];
        }
        /*
	 * printf("chipmodel(ascii hex): %x %x %x %x %x %x %x %x\n", chipmodel[0], chipmodel[1],
         * chipmodel[2], chipmodel[3], chipmodel[4], chipmodel[5], chipmodel[6], chipmodel[7]);
         */
    } else {
        /* printf("read chipmodel err\n"); */
    }
    return ret;
}

/**
 * @brief  cs_command_set_phone_posture
 * @param  mode:
 *         横屏姿态		0x00
 *         竖屏姿态		0x01
 * @retval 0:success, -1: fail
 */
char cs_command_set_phone_posture(unsigned char mode)
{
    char ret = 0;
    unsigned char retry = RETRY_NUM;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    /* 有拓展其他模式需要同步更新 */
    if ((mode != 0x00) && (mode != 0x01)) {
        LOG_ERR("mode param error...\r\n");
        return -1;
    }

    cs_press_wakeup_iic();

    temp_data_w[0] = mode;
    cs_press_iic_write(AP_PHONE_PPSTURE_REG, temp_data_w, 1); /* 写入手机姿态指令 */

    temp_data_w[0] = 0xB9;
    temp_data_w[1] = 0x47;

    cs_press_iic_write(0x01, temp_data_w, 2); /* 写入生效 */
    cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

    do {
        ret = cs_press_iic_read(0x01, temp_data_r, 2);
        if ((ret == 0) && (temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
            LOG_DEBUG("write enable\n");
        } else {
            ret = -1;
            LOG_ERR("write no ready\n");
        }
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    temp_data_r[0] = 0xFF;
    ret = cs_press_iic_read(AP_PHONE_PPSTURE_REG, temp_data_r, 1);  /* 测试是否写入成功 */
    if ((ret == 0) && (temp_data_r[0] == mode)) {
        LOG_DEBUG("set phone_posture success\n");
    } else {
        ret = -1;
        LOG_ERR("set phone_posture err\n");
    }

    return ret;
}
/**
 * @brief  cs_dynamic_register_dac_scan
 * @param  dynamic_register_data
 * @retval 0:success, -1: fail
 */
char cs_dynamic_register_dac_scan(short *dynamic_register_data)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    unsigned char retry = RETRY_NUM;

    cs_press_wakeup_iic();

    temp_data = 0;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xec 0x00 error...\r\n");
        ret = -1;
    }
    temp_data = 0xA5;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xec 0xA5 error...\r\n");
        ret = -1;
    }
    temp_data = 0;
    ret = cs_press_iic_write(0xed, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xed error...\r\n");
        ret = -1;
    }

    cs_press_delay_ms(500);

    do {
        ret = cs_press_iic_read(0xed, &byte_num, 1);
        if (ret != 0) {
            LOG_ERR("iic read 0xed error...\r\n");
            ret = -1;
        } else {
            if (byte_num >= 2) {
                ret = cs_press_iic_read(0xee, read_temp, byte_num);
                if (ret != 0) {
                    LOG_ERR("iic read error...\r\n");
                    ret = -1;
                } else {
                    checksum = cal_check_sum(read_temp, byte_num-2);
                    if (checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) |
		    	                read_temp[byte_num-2])) {
                        for (i = 0; i < (byte_num-2)/2; i++) {
                            dynamic_register_data[i] = ((short)(read_temp[2*i+0] & 0xff) |
                                                       (short)((read_temp[2*i+1]<<8) & 0xff00));
                            /* LOG_DEBUG("%d,", dynamic_register_data[i]); */
                        }
                        /* LOG_DEBUG("\r\n"); */
                    } else {
                        /* checksum校验失败 */
                        LOG_ERR("check error...\r\n");
                        ret = -1;
                    }
                }
            } else {
                LOG_ERR("data not readay...\r\n");
                ret = -1;
            }
        }

        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    if (ret != 0) {
        ret = -2;
        LOG_ERR("ready num read timeout\n");
    }
    if (dynamic_register_data[0] == 0xAA) {
        LOG_DEBUG("DAC SCAN Test success\n");
    } else {
        ret = -3;
        LOG_ERR("DAC SCAN Test fail\n");
    }

    temp_data = 0;
    cs_press_iic_write(0xed, &temp_data, 1);
    cs_press_iic_write(0xec, &temp_data, 1);

    return ret;
}

/* 读取校准测试数据start */
static driver_state_e cal_state_driver = E_STATE_DRIVER_START;
/**
 * @brief  cs_dynamic_register_cal_function_read
 * @param  debugmode_register: value of the register mode setting
 *          dynamic_register_data: value of the dynamic register
 * @retval 0:success, Non-0: fail
 */
static char cs_dynamic_register_cal_function_read(unsigned char debugmode_register,
                                                 short *dynamic_register_data)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    char dynamic_data_out[500] = {0};
    int pln = 0;

    switch (cal_state_driver) {
    case E_STATE_DRIVER_START:
        cs_press_wakeup_iic();

        temp_data = 0;
        ret = cs_press_iic_write(0xec, &temp_data, 1);
        if (ret != 0) {
            LOG_ERR("iic write 0xec 0x00 error...\r\n");
            return -1;
        }
        ret = cs_press_iic_write(0xec, &debugmode_register, 1);
        if (ret != 0) {
            LOG_ERR("iic write 0xec 0x%x error...\r\n", debugmode_register);
            return -1;
        }
        temp_data = 0;
        ret = cs_press_iic_write(0xed, &temp_data, 1);
        if (ret != 0) {
            LOG_ERR("iic write 0xed error...\r\n");
            return -1;
        }

        cal_state_driver = E_STATE_DRIVER_LOOP;
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
        fallthrough;
    case E_STATE_DRIVER_LOOP:
        ret = cs_press_iic_read(0xed, &byte_num, 1);
        if (ret != 0) {
            cal_state_driver = E_STATE_DRIVER_START;
            LOG_ERR("iic read 0xed error...\r\n");
            return -1;
        } else {
            if (byte_num >= 2) {
                ret = cs_press_iic_read(0xee, read_temp, byte_num);
                if (ret != 0) {
                    cal_state_driver = E_STATE_DRIVER_START;
                    LOG_ERR("iic read error...\r\n");
                    return -1;
                }

                checksum = cal_check_sum(read_temp, byte_num-2);
                if (checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) |
    	    	             read_temp[byte_num-2])) {
                    temp_data = 0;
                    cs_press_iic_write(0xed, &temp_data, 1);

                    for (i = 0; i < (byte_num-2)/2; i++) {
                        dynamic_register_data[i] = ((short)(read_temp[2*i+0] & 0xff) |
    		    	                       (short)((read_temp[2*i+1]<<8) & 0xff00));
                        pln += sprintf(dynamic_data_out+pln, "%d,", dynamic_register_data[i]);
                    }
                    printk("%s\r\n", dynamic_data_out);
                } else {
                    cal_state_driver = E_STATE_DRIVER_START;
                    LOG_ERR("check error...\r\n");
                    return -1;
                }
            } else {
                /* LOG_ERR("data not readay...\r\n"); */
                return -1;
            }
        }
        break;
    default:
        return -1;
        break;
    }

    return 0;
}
/**
 * @brief  cs_dynamic_cal_data_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_cal_data_read(unsigned int lenth)
{
    char ret = 0;
    unsigned int i = 0;
    short cal_data[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;

    for (i = 0; i < lenth; i++) {
        ret = cs_dynamic_register_cal_function_read(0xF4, cal_data);
        cs_press_delay_ms(10);
    }

    cal_state_driver = E_STATE_DRIVER_START;
    cs_press_iic_write(0xed, &temp_data, 1);
    cs_press_iic_write(0xec, &temp_data, 1);

    return ret;
}
/* 读取校准测试数据over */
/* 读取电容原始ADC start */
/**
 * @brief  cs_dynamic_tkadc_data_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_tkadc_data_read(unsigned int lenth)
{
    char ret = 0;
    unsigned int i = 0;
    short tkadc_data[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;

    for (i = 0; i < lenth; i++) {
        ret = cs_dynamic_register_cal_function_read(0x16, tkadc_data);
        cs_press_delay_ms(10);
    }

    cal_state_driver = E_STATE_DRIVER_START;
    cs_press_iic_write(0xed, &temp_data, 1);
    cs_press_iic_write(0xec, &temp_data, 1);

    return ret;
}
/* 读取电容原始ADC over */
/* 读取电容rawdata数据 start */
/**
 * @brief  cs_dynamic_tk_rawdata_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_tk_rawdata_read(unsigned int lenth)
{
    char ret = 0;
    unsigned int i = 0;
    short tk_rawdata[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;

    for (i = 0; i < lenth; i++) {
        ret = cs_dynamic_register_cal_function_read(0x17, tk_rawdata);
        cs_press_delay_ms(10);
    }

    cal_state_driver = E_STATE_DRIVER_START;
    cs_press_iic_write(0xed, &temp_data, 1);
    cs_press_iic_write(0xec, &temp_data, 1);

    return ret;
}
/* 读取电容rawdata数据 over */
/* 读取BASE_CAP（寄生电容） start */
/**
 * @brief  cs_dynamic_basecap_data_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_basecap_data_read(long *basecap_data)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    unsigned char retry = RETRY_NUM;

    cs_press_wakeup_iic();

    temp_data = 0;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xec 0x00 error...\r\n");
        ret = -1;
    }
    temp_data = 0xC0;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xec 0xC0 error...\r\n");
        ret = -1;
    }
    temp_data = 0;
    ret = cs_press_iic_write(0xed, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xed error...\r\n");
        ret = -1;
    }

    cs_press_delay_ms(500);

    do {
        ret = cs_press_iic_read(0xed, &byte_num, 1);
        if (ret != 0) {
            LOG_ERR("iic read 0xed error...\r\n");
            ret = -1;
        } else {
            if (byte_num >= 2) {
                ret = cs_press_iic_read(0xee, read_temp, byte_num);
                if (ret != 0) {
                    LOG_ERR("iic read error...\r\n");
                    ret = -1;
                } else {
                    checksum = cal_check_sum(read_temp, byte_num-2);
                    if (checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) |
		    	             read_temp[byte_num-2])) {
                        for (i = 0; i < (byte_num-2)/4; i++) {
                            basecap_data[i] = ((long)(read_temp[4*i+0] & 0xff) |
			    	              (long)((read_temp[4*i+1]<<8) & 0xff00) |
                                    (long)((read_temp[4*i+2]<<16) & 0xff0000) |
                                    (long)((read_temp[4*i+3]<<24) & 0xff000000));
                            LOG_DEBUG("basecap_data[%d]:%ld\r\n", i, basecap_data[i]);
                        }
                    } else {
                        LOG_ERR("check error...\r\n");
                        ret = -1;
                    }
                }
            } else {
                LOG_ERR("data not readay...\r\n");
                ret = -1;
            }
        }
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    if (ret != 0) {
        ret = -2;
        LOG_ERR("ready num read timeout\n");
    }

    temp_data = 0;
    cs_press_iic_write(0xed, &temp_data, 1);
    cs_press_iic_write(0xec, &temp_data, 1);

    return ret;
}

/* 读取BASE_CAP（寄生电容） over */
/* 读取电容通断测试信息 start */
/**
 * @brief  cs_dynamic_cap_detection_read
 * @param  lenth: the lenth of read
 * @retval 0:success, Non-0: fail
 */
char cs_dynamic_cap_detection_read(short *cap_detection)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char num = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    unsigned char retry = RETRY_NUM;

    cs_press_wakeup_iic();

    temp_data = 0;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xec 0x00 error...\r\n");
        ret = -1;
    }
    temp_data = 0xC1;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xec 0xC1 error...\r\n");
        ret = -1;
    }
    temp_data = 0;
    ret = cs_press_iic_write(0xed, &temp_data, 1);
    if (ret != 0) {
        LOG_ERR("iic write 0xed error...\r\n");
        ret = -1;
    }

    cs_press_delay_ms(500);

    do {
        ret = cs_press_iic_read(0xed, &byte_num, 1);
        if (ret != 0) {
            LOG_ERR("iic read 0xed error...\r\n");
            ret = -1;
        } else {
            if (byte_num >= 2) {
                ret = cs_press_iic_read(0xee, read_temp, byte_num);
                if (ret != 0) {
                    LOG_ERR("iic read error...\r\n");
                    ret = -1;
                } else {
                    checksum = cal_check_sum(read_temp, byte_num-2);
                    if (checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) |
		    	             read_temp[byte_num-2])) {
                        for (i = 0; i < (byte_num-2)/2; i++) {
                            cap_detection[i] = ((short)(read_temp[2*i+0] & 0xff) |
			    	               (short)((read_temp[2*i+1]<<8) & 0xff00));
                            /* printf("%d,", cap_detection[i]); */
                        }
                        /* printf("\r\n"); */
                    } else {
                        LOG_ERR("check error...\r\n");
                        ret = -1;
                    }
                }
            } else {
                LOG_ERR("data not readay...\r\n");
                ret = -1;
            }
        }

        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
    } while ((ret != 0) && (retry--));

    if (ret != 0) {
        ret = -2;
        LOG_ERR("ready num read timeout\n");
    }

    for (num = 0; num < CAP_USE_CH; num++) {
        if ((cap_detection[0] & (1<<num)) == ON_DETECTION) {
            LOG_DEBUG("CAP[%d] detection on, test pass\n", num);
        } else {

            ret = -3;
            LOG_ERR("CAP[%d] detection off, test fail\n", num);
        }
    }

    temp_data = 0;
    cs_press_iic_write(0xed, &temp_data, 1);
    cs_press_iic_write(0xec, &temp_data, 1);

    return ret;
}
/* 读取电容通断测试信息 over */
/**
 * @brief  cs_static_register_cap_calibration_factor
 * @param  cap_calibration_factor:
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_cap_calibration_factor(short *cap_calibration_factor)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* calibration_factor*1000 */
    ret |= cs_press_iic_read(AP_CAP_CALIBRATION_FACTOR_REG, read_temp, 2*CAP_USE_CH);
    if (ret == 0) {
        for (i = 0; i < CAP_USE_CH; i++) {
            cap_calibration_factor[i] = ((short)(read_temp[i*2] & 0xff) |
		                        (short)((read_temp[i*2+1]<<8) & 0xff00));
            LOG_DEBUG("fw_cap_calibration_factor[%d]: %d \n", i, cap_calibration_factor[i]);
        }
    } else {
        LOG_ERR("read fw cap calibration factor err\n");
    }

    return ret;
}
/**
 * @brief  cs_static_register_cap_edge_calibration_data
 * @param  cap_calibration_factor:
 * @retval 0:success, Non-0: fail
 */
char cs_static_register_cap_edge_calibration_data(short *cap_edge_calibration_data)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    /* cap_edge_calibration_data */
    ret |= cs_press_iic_read(AP_CAP_EDGE_CALIBRATION_DATA_REG, read_temp, CAP_USE_CH*2);
    if (ret == 0) {
        for (i = 0; i < CAP_USE_CH; i++) {
            cap_edge_calibration_data[i] = ((short)(read_temp[i*2] & 0xff) |
		                           (short)((read_temp[i*2+1]<<8) & 0xff00));
            LOG_DEBUG("cap_edge_calibration_data[%d]: %d \n", i, cap_edge_calibration_data[i]);
        }
    } else {
        LOG_ERR("read fw cap edge calibration data err\n");
    }

    return ret;
}
/**
 * @brief  cs_command_set_dome_key
 * @param  temperature
 * @retval 0:success, Non-0: fail
 */
char cs_command_set_dome_key(unsigned char *dome_key)
{
    char ret = 0;
    unsigned char temp_data_w[AP_DOME_PARAMETER_BYTE_NUM] = {0};
    unsigned char temp_data_r[AP_DOME_PARAMETER_BYTE_NUM] = {0xFF, 0xFF};
    int i;
    unsigned char check_flag = 0;

    cs_press_wakeup_iic();

    for(i=0; i<AP_DOME_PARAMETER_BYTE_NUM; i++)
    {
        temp_data_w[i] = dome_key[i];
    }
    cs_press_iic_write(AP_DOME_KEY_REG, temp_data_w, AP_DOME_PARAMETER_BYTE_NUM);  /* 写入dome指令 */

    cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

    temp_data_r[0] = 0xFF;
    temp_data_r[1] = 0xFF;
    ret = cs_press_iic_read(AP_DOME_KEY_REG, temp_data_r, AP_DOME_PARAMETER_BYTE_NUM);
    if (ret == 0) {
        for(i=0; i<AP_DOME_PARAMETER_BYTE_NUM; i++)
        {
            if(temp_data_r[i] != dome_key[i])
            {
                check_flag = 1;
            }
        }

        if(check_flag == 0)
        {
            LOG_DEBUG("set dome key success\n");
        }else{
            ret = -1;
            LOG_ERR("set dome key err\n");
        }

    } else {
        ret = -1;
        LOG_ERR("set dome key err\n");
    }

    return ret;
}

/**
 * @brief  cs_command_set_machine_temperature
 * @param  temperature
 * @retval 0:success, Non-0: fail
 */
char cs_command_set_machine_temperature(char temperature)
{
    char ret = 0;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0xFF, 0xFF};

    cs_press_wakeup_iic();

    temp_data_w[0] = temperature;
    temp_data_w[1] = 0 - temperature;
    cs_press_iic_write(AP_MACHINE_TEMPERATUREE_REG, temp_data_w, 2);  /* 写入机器温度指令 */

    cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

    temp_data_r[0] = 0xFF;
    temp_data_r[1] = 0xFF;
    ret = cs_press_iic_read(AP_MACHINE_TEMPERATUREE_REG, temp_data_r, 2);
    if ((ret == 0) && (temp_data_r[0] == temp_data_w[0]) && (temp_data_r[1] == temp_data_w[1])) {
        LOG_DEBUG("set machine temperature success\n");
    } else {
        ret = -1;
        LOG_ERR("set machine temperature err\n");
    }

    return ret;
}
/**
 * @brief  cs_static_register_calibration_factor_default
 * @param  calibration_factor_default
 * @retval 0:success, -1: fail
 */
char cs_static_register_calibration_factor_default(short *calibration_factor_default)
{
    char ret = 0;
    unsigned char i = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    ret |= cs_press_iic_read(AP_CALBRATION_READ_REG, read_temp, AFE_USE_CH*2);  /* read ready */
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            calibration_factor_default[i] = ((short)(read_temp[2*i + 0] & 0xff) |
		                            (short)((read_temp[2*i + 1]<<8) & 0xff00));
            LOG_DEBUG("calibration_factor_default[%d]: %d \n", i, calibration_factor_default[i]);
        }
    } else {
        LOG_ERR("read calibration_factor_default err\n");
        ret = -1;
    }

    return ret;
}
#endif /* NDT IIC Protocol */

/* procfs api */
static int cs_proc_calibration_param_show(struct seq_file *m, void *v)
{
#if 0
    int ret = 0;
    int read_coeffs[CH_NUM];
    int i;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    cs_press_wakeup_iic();
    ret |= cs_press_iic_read(AP_RD_CAIL_REG, read_temp, CS_CALI_PARA_LENGTH);  /* calibrate coef */

    if (ret == 0) {
        for (i = 0 ; i < CH_NUM ; i++) {
            read_coeffs[i] = ((unsigned short)read_temp[i*2+0]<<8) | read_temp[i*2+1];
            seq_printf(m, "%05d ", read_coeffs[i]);
        }
        seq_printf(m, "\n");
    } else {
        seq_printf(m, "read coefs fail!\n");
    }
    return 0;
#else
    short calibration_factor[AFE_USE_CH];
    char ret = 0;
    int i;

    cs_press_wakeup_iic();
    ret = cs_static_register_calibration_factor(calibration_factor);
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            seq_printf(m, "%d ", calibration_factor[i]);
        }
        seq_printf(m, "\n");
    } else {
        seq_printf(m, "read coefs fail!\n");
    }
    return 0;
#endif
}

static int cs_proc_calicoef_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_calibration_param_show, NULL);
}

static int cs_proc_fw_info_show(struct seq_file *m, void *v)
{
#if 0
    char ret = 0;

    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    cs_press_wakeup_iic();
    ret |= cs_press_iic_read(AP_VERSION_REG, read_temp, CS_FW_VERSION_LENGTH);  /* FW Version */
    if (ret == 0) {
        seq_printf(m, "fw_ver: %d %d %d %d\n",
             read_temp[0], read_temp[1], read_temp[2], read_temp[3]);
    } else {
        seq_printf(m, "read fw info err\n");
    }
    return 0;
#else
    unsigned char fw_version[4];
    char ret = 0;

    cs_press_wakeup_iic();
    ret = cs_static_register_fw_version(fw_version);
    if (ret == 0) {
        seq_printf(m, "fw_ver: %d %d %d %d\n",
             fw_version[0], fw_version[1], fw_version[2], fw_version[3]);
    } else {
        seq_printf(m, "read fw info err\n");
    }

    return 0;
#endif
}

static int cs_proc_fw_info_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_fw_info_show, NULL);
}

static int cs_proc_show(struct seq_file *m, void *v)
{
    return 0;
}

static int cs_proc_open(struct inode *inode, struct file *filp)
{
    return single_open(filp, cs_proc_show, NULL);
}

static ssize_t cs_proc_write(struct file *file, const char __user *buf,
                             size_t count, loff_t *offset)
{
    char *kbuf = NULL;

    kbuf = kzalloc(count, GFP_KERNEL);
    if (!kbuf) {
        goto exit;
    }
    if (copy_from_user(kbuf, buf, count)) {
        goto exit_kfree;
    }
exit_kfree:
    kfree(kbuf);
exit:
    return count;
}

static int cs_proc_adctouV_factor_show(struct seq_file *m, void *v)
{
    long adc_to_uV_factor;
    char ret = 0;

    cs_press_wakeup_iic();
    ret = cs_static_register_adc_to_uV_factor(&adc_to_uV_factor);
    if (ret == 0) {
        seq_printf(m, "%ld \n", adc_to_uV_factor);
    } else {
        seq_printf(m, "read adc_to_uV_factor fail!\n");
    }
    return 0;
}

static int cs_proc_adctouV_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_adctouV_factor_show, NULL);
}

static int cs_proc_dactouV_factor_show(struct seq_file *m, void *v)
{
    short dac_to_uV_factor;
    char ret = 0;

    cs_press_wakeup_iic();
    ret = cs_static_register_dac_to_uV_factor(&dac_to_uV_factor);
    if (ret == 0) {
        seq_printf(m, "%d \n", dac_to_uV_factor);
    } else {
        seq_printf(m, "read dac_to_uV_factor fail!\n");
    }
    return 0;
}

static int cs_proc_dactouV_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_dactouV_factor_show, NULL);
}

static int cs_proc_sensor_offset_show(struct seq_file *m, void *v)
{
    short sensor_offset[AFE_USE_CH] = {0};
    char ret = 0;
    int i = 0;

    cs_press_wakeup_iic();
    ret = cs_static_register_sensor_offset(sensor_offset);
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            seq_printf(m, "%d ", sensor_offset[i]);
        }
        seq_printf(m, "\n");
    } else {
        seq_printf(m, "read sensor_offset fail!\n");
    }
    return 0;
}

static int cs_proc_sensor_offset_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_sensor_offset_show, NULL);
}

static int cs_proc_temperature_value_show(struct seq_file *m, void *v)
{
    char ret = 0;
    CS_STATIC_TEMPERATURE static_temperature;

    cs_press_wakeup_iic();
    ret = cs_static_register_temperature_value(&static_temperature);
    if (ret == 0) {
        /*
         * seq_printf(m, "temperature:%d *10, adc:%d, ctk[0]:%d, ctk[1]:%d, ctb[0]:%d, ctb[1]:%d\n",
         * static_temperature.temperature, static_temperature.temperature_adc,
         * static_temperature.temperature_ctk[0],static_temperature.temperature_ctk[1],
         * static_temperature.temperature_ctb[0],static_temperature.temperature_ctb[1]);
         */
        seq_printf(m, "%d %d %d %d %d %d \n",
        static_temperature.temperature, static_temperature.temperature_adc,\
        static_temperature.temperature_ctk[0], static_temperature.temperature_ctk[1],\
        static_temperature.temperature_ctb[0], static_temperature.temperature_ctb[1]);
    } else {
        seq_printf(m, "read temperature_value fail!\n");
    }
    return 0;
}

static int cs_proc_temperature_value_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_temperature_value_show, NULL);
}

static int cs_proc_sensor_detection_show(struct seq_file *m, void *v)
{
    char ret = 0;
    signed short int word_temp[30] = {0};

    ret = cs_dynamic_register_sensor_detection(word_temp);
    if (ret == 0) {
        seq_printf(m, "ret:%d, sensor detection on, test pass, %d \n", ret, word_temp[0]);
    } else {
        seq_printf(m, "ret:%d, sensor detection off, test fail, %d \n", ret, word_temp[0]);
    }
    return 0;
}

static int cs_proc_sensor_detection_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_sensor_detection_show, NULL);
}

static int cs_proc_enter_inner_show(struct seq_file *m, void *v)
{
    char ret = 0;

    ret = cs_static_register_enter_inner();
    if (ret == 0) {
        seq_printf(m, "enter inner success\n");
    } else {
        seq_printf(m, "enter inner fail, ret:%d \n", ret);
    }
    return 0;
}

static int cs_proc_enter_inner_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_enter_inner_show, NULL);
}

static int cs_proc_exit_inner_show(struct seq_file *m, void *v)
{
    char ret = 0;

    ret = cs_static_register_exit_inner();
    if (ret == 0) {
        seq_printf(m, "exit inner success\n");
    } else {
        seq_printf(m, "exit inner fail, ret:%d\n", ret);
    }
    return 0;
}

static int cs_proc_exit_inner_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_exit_inner_show, NULL);
}

static int cs_proc_enter_factor_show(struct seq_file *m, void *v)
{
    char ret = 0;

    ret = cs_static_register_enter_factor();
    if (ret == 0) {
        seq_printf(m, "enter factor success\n");
    } else {
        seq_printf(m, "enter factor fail, ret:%d\n", ret);
    }
    return 0;
}

static int cs_proc_enter_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_enter_factor_show, NULL);
}

static int cs_proc_exit_factor_show(struct seq_file *m, void *v)
{
    char ret = 0;

    ret = cs_static_register_exit_factor();
    if (ret == 0) {
        seq_printf(m, "exit factor success\n");
    } else {
        seq_printf(m, "exit factor fail, ret:%d \n", ret);
    }
    return 0;
}

static int cs_proc_exit_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_exit_factor_show, NULL);
}

/* 全局数据结构 */
static struct {
    volatile bool continuous_mode;  /* 连续读取模式标志 */
} g_control_data;

static int cs_proc_pressure_sensor_show(struct seq_file *m, void *v)
{
    seq_printf(m, "=== Pressure Sensor Control ===\n");
    seq_printf(m, "Usage:\n");
    seq_printf(m, "  echo 1      > /proc/cs_press    # Single read\n");
    seq_printf(m, "  echo 100    > /proc/cs_press    # Read 100 times\n");
    seq_printf(m, "  echo start  > /proc/cs_press    # Start continuous reading\n");
    seq_printf(m, "  echo stop   > /proc/cs_press    # Stop continuous reading\n");
    seq_printf(m, "Data is automatically printed to kernel log (view with dmesg)\n");

    return 0;
}

static int cs_proc_pressure_sensor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_pressure_sensor_show, NULL);
}

static ssize_t cs_proc_event_polling_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    int i;
    short event_data[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    char ret = 0;
    int read_count, retry_count;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析命令 */
    if (strcmp(cmd, "start") == 0) {
        /* 启动连续读取模式 */
        g_control_data.continuous_mode = true;
        LOG_DEBUG("cs_press: Starting continuous data reading...\n");

        /* 在后台线程中模拟连续读取 */
        i = 0;
        while (g_control_data.continuous_mode) {
            ret = cs_dynamic_register_interface_function_read(0x24, event_data);
            if(ret == 0){
                i++;
            }
            /* cs_press_delay_ms(10); */
        }

        LOG_DEBUG("cs_press: Continuous reading stopped. Total reads: %d\n", i);
    } else if (strcmp(cmd, "stop") == 0) {
        /* 停止连续读取模式 */
        if (g_control_data.continuous_mode) {
            g_control_data.continuous_mode = false;

            event_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
            cs_press_iic_write(0xf6, &temp_data, 1);
            cs_press_iic_write(0xf7, &temp_data, 1);

            LOG_DEBUG("cs_press: Stop command received\n");
        } else {
            LOG_DEBUG("cs_press: Not in continuous mode, nothing to stop\n");
        }
    } else {
        /* 尝试解析为数字 */
        if (kstrtoint(cmd, 10, &num_reads) == 0) {
            if (num_reads == 1) {
                /* 单次读取 */
                LOG_DEBUG("cs_press: Single read:\n");
                /* cs_dynamic_event_interaction_polling_read(1); */
                cs_dynamic_register_interface_function_read(0x24, event_data);

                event_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xf6, &temp_data, 1);
                cs_press_iic_write(0xf7, &temp_data, 1);
            } else if (num_reads > 1 && num_reads <= 10000) {
                /* 多次读取 */
                LOG_DEBUG("cs_press: Reading %d times:\n", num_reads);
                
                read_count = 0;
                retry_count = 0;
                while((read_count<num_reads) && (retry_count<READ_TIMEOUT)){
                    ret = cs_dynamic_register_interface_function_read(0x24, event_data);
                    if(ret == 0){
                        read_count++;
                        retry_count = 0;
                    }else{
                        retry_count++;
                    }
                }

                event_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xf6, &temp_data, 1);
                cs_press_iic_write(0xf7, &temp_data, 1);

                LOG_DEBUG("cs_press: Completed %d reads\n", num_reads);
            } else {
                LOG_ERR("cs_press: Invalid read count: %d (1-10000 supported)\n", num_reads);
                return -EINVAL;
            }
        } else {
            LOG_ERR("cs_press: Unknown command: %s\n", cmd);
            return -EINVAL;
        }
    }

    return count;
}

static ssize_t cs_proc_event_interrupt_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    int i, num;
    char ret = 0;
    unsigned char read_temp[STATIC_EVENT_BYTE_NUM] = {0};
    short event_data[(STATIC_EVENT_BYTE_NUM-2)/2] = {0};
    signed short int checksum = 0;
    char event_data_out[500] = {0};
    int pln = 0;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析命令 */
    if (strcmp(cmd, "start") == 0) {
        /* 启动连续读取模式 */
        g_control_data.continuous_mode = true;
        LOG_DEBUG("cs_press: Starting continuous data reading...\n");

        /* 在后台线程中模拟连续读取 */
        i = 0;
        while (g_control_data.continuous_mode) {
            /* cs_static_register_event_interaction_interrupt_read(i); */
	        /* event interaction */
            ret = cs_press_iic_read(AP_STATIC_EVENT_REG, read_temp, STATIC_EVENT_BYTE_NUM);
            if (ret == 0) {
                checksum = cal_check_sum(read_temp, STATIC_EVENT_BYTE_NUM-2);  /* 计算校验和 */
                if (checksum == (short int)(((read_temp[STATIC_EVENT_BYTE_NUM-1]<<8)&0xff00)|
                                read_temp[STATIC_EVENT_BYTE_NUM-2])) {
                    for (num = 0; num < (STATIC_EVENT_BYTE_NUM-2)/2; num++) {
                        event_data[num] = ((short)(read_temp[2*num+0] & 0xff) |
                                          (short)((read_temp[2*num+1]<<8) & 0xff00));
                        pln += sprintf(event_data_out+pln, "%d,", event_data[num]);
                    }
                    printk("%s\r\n", event_data_out);
                } else {
                    /* checksum校验失败 */
                    LOG_ERR("check error...\r\n");
                }
            } else {
                LOG_ERR("IIC read err\n");
            }

            cs_press_delay_ms(10);
            i++;
        }

        LOG_DEBUG("cs_press: Continuous reading stopped. Total reads: %d\n", i);
    } else if (strcmp(cmd, "stop") == 0) {
        /* 停止连续读取模式 */
        if (g_control_data.continuous_mode) {
            g_control_data.continuous_mode = false;

            LOG_DEBUG("cs_press: Stop command received\n");
        } else {
            LOG_DEBUG("cs_press: Not in continuous mode, nothing to stop\n");
        }
    } else {
        /* 尝试解析为数字 */
        if (kstrtoint(cmd, 10, &num_reads) == 0) {
            if (num_reads == 1) {
                /* 单次读取 */
                LOG_DEBUG("cs_press: Single read:\n");
                cs_static_register_event_interaction_interrupt_read(1);

            } else if (num_reads > 1 && num_reads <= 10000) {
                /* 多次读取 */
                LOG_DEBUG("cs_press: Reading %d times:\n", num_reads);
                cs_static_register_event_interaction_interrupt_read(num_reads);

                LOG_DEBUG("cs_press: Completed %d reads\n", num_reads);
            } else {
                LOG_ERR("cs_press: Invalid read count: %d (1-10000 supported)\n", num_reads);
                return -EINVAL;
            }
        } else {
            LOG_ERR("cs_press: Unknown command: %s\n", cmd);
            return -EINVAL;
        }
    }

    return count;
}

static ssize_t cs_proc_switch_key_mode_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    char ret = 0;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &num_reads) == 0) {
        if (num_reads > 255) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", num_reads);
            return -EINVAL;
        }

        ret = cs_command_switch_key_mode(num_reads);
        if (ret == 0) {
            LOG_INFO("cs_press: switch key mode success %d, value:%d \n", ret, num_reads);
        } else {
            LOG_ERR("cs_press: switch key mode err %d\n", ret);
            return -EINVAL;
        }
    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static ssize_t cs_proc_switch_period_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    char ret = 0;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &num_reads) == 0) {
        if (num_reads > 255) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", num_reads);
            return -EINVAL;
        }

        ret = cs_command_switch_period(num_reads);
        if (ret == 0) {
            LOG_INFO("cs_press: switch period success %d, value:%d \n", ret, num_reads);
        } else {
            LOG_ERR("cs_press: switch period err %d\n", ret);
            return -EINVAL;
        }
    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static ssize_t cs_proc_algorithm_parameter_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    unsigned char config_param[ALGORITHM_PARAMETER_BYTE_NUM] = {0};
    int ret;
    char input[NAME_MAX_LENS];
    char *buffer, *p, *token;
    unsigned int value;
    int i = 0;

    if (count >= sizeof(input))
        return -EINVAL;

    if (copy_from_user(input, buf, count))
        return -EFAULT;

    input[count] = '\0';

    /* 去除换行符 */
    if (input[count - 1] == '\n')
        input[count - 1] = '\0';

    buffer = kstrdup(input, GFP_KERNEL);
    if (!buffer)
        return -ENOMEM;

    p = buffer;

    /* 使用strsep分割字符串 */
    while ((token = strsep(&p, " ")) != NULL && i < 32) {
        if (token[0] == '\0')
            continue;

        if (kstrtouint(token, 0, &value) == 0 && value <= 255) {
            config_param[i++] = (unsigned char)value;
            printk(KERN_INFO "cs_press: %s -> %u\n", token, value);
        }
    }
    kfree(buffer);

    if (i != ALGORITHM_PARAMETER_BYTE_NUM) {
        LOG_ERR("cs_press: parameter num err, %d\n", i);
        return -EINVAL;
    }

    ret = cs_command_config_algorithm_parameter(config_param);
    if (ret == 0) {
        LOG_INFO("cs_press: config algorithm parameter success %d\n", ret);
    } else {
        LOG_ERR("cs_press: config algorithm parameter err %d\n", ret);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_cpuid_pdid_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char cpuid[AP_CPUID_BYTE_NUM] = {0};
    unsigned char pdid[AP_PDID_BYTE_NUM] = {0};

    cs_press_wakeup_iic();

    ret = cs_static_register_cpuid_pdid(cpuid, pdid);
    if (ret == 0) {
        seq_printf(m, "cpuid(hex): %x %x %x %x\n", cpuid[0], cpuid[1], cpuid[2], cpuid[3]);
        seq_printf(m, "pdid(hex): %x %x %x %x\n", pdid[0], pdid[1], pdid[2], pdid[3]);
    } else {
        seq_printf(m, "read id err, ret: %d\n", ret);
    }
    return 0;

}
static int cs_proc_cpuid_pdid_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_cpuid_pdid_show, NULL);
}

static int cs_proc_chipmodel_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char chipmodel[AP_CHIP_MODEL_BYTE_NUM] = {0};

    cs_press_wakeup_iic();

    ret = cs_static_register_chipmodel(chipmodel);
    if (ret == 0) {
        seq_printf(m, "chipmodel(ascii hex): %x %x %x %x %x %x %x %x\n", chipmodel[0], chipmodel[1],
        chipmodel[2], chipmodel[3], chipmodel[4], chipmodel[5], chipmodel[6], chipmodel[7]);
    } else {
        seq_printf(m, "read chipmodel err, ret: %d\n", ret);
    }
    return 0;
}
static int cs_proc_chipmodel_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_chipmodel_show, NULL);
}

static int cs_proc_soft_reset_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char temp_data_w[2] = {0};

    cs_press_wakeup_iic();

    temp_data_w[0] = 0xB5;
    temp_data_w[1] = 0x4B;

    /* soft reset command */
    ret = cs_press_iic_write(0x01, temp_data_w, 2);
    if (ret == 0) {
        seq_printf(m, "soft reset ic success\n");
    } else {
        seq_printf(m, "soft reset ic fail, ret:%d \n", ret);
    }

    return 0;
}
static int cs_proc_soft_reset_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_soft_reset_show, NULL);
}

static int cs_rst_register_read_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char rst_register[AP_RST_REGISTER_BYTE_NUM] = {0};
    unsigned char temp_data_w[2] = {0};

    cs_press_wakeup_iic();

    ret = cs_press_iic_read(0xB6, rst_register, AP_RST_REGISTER_BYTE_NUM);
    if (ret == 0) {
        seq_printf(m, "rst_register(ascii hex): %x %x %x %x \n", rst_register[0], rst_register[1],
        rst_register[2], rst_register[3]);
    } else {
        seq_printf(m, "read rst_register err, ret: %d\n", ret);
    }

#if 1  //手动更新复位源寄存器 .

    temp_data_w[0] = 0xB6;
    temp_data_w[1] = 0x4A;

    /* Manually update the reset source register */
    ret = cs_press_iic_write(0x01, temp_data_w, 2);
    if (ret == 0) {
        seq_printf(m, "Manually update the reset source register success\n");
    } else {
        seq_printf(m, "Manually update the reset source register fail, ret:%d \n", ret);
    }

#endif

    return 0;
}
static int cs_proc_rst_register_read_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_rst_register_read_show, NULL);
}

static int cs_proc_rst_register_clear_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char temp_data_w[2] = {0};

    cs_press_wakeup_iic();

    temp_data_w[0] = 0xB7;
    temp_data_w[1] = 0x49;

    /* rst register clear command */
    ret = cs_press_iic_write(0x01, temp_data_w, 2);
    if (ret == 0) {
        seq_printf(m, "rst register clear success\n");
    } else {
        seq_printf(m, "rst register clear fail, ret:%d \n", ret);
    }

    return 0;
}
static int cs_proc_rst_register_clear_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_rst_register_clear_show, NULL);
}

static int cs_proc_wdt_reset_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char temp_data_w[2] = {0};

    cs_press_wakeup_iic();

    temp_data_w[0] = 0xB8;
    temp_data_w[1] = 0x48;

    /* wdt reset command */
    ret = cs_press_iic_write(0x01, temp_data_w, 2);
    if (ret == 0) {
        seq_printf(m, "wdt reset ic success\n");
    } else {
        seq_printf(m, "wdt reset ic fail, ret:%d \n", ret);
    }

    return 0;
}
static int cs_proc_wdt_reset_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_wdt_reset_show, NULL);
}

static ssize_t cs_proc_phone_posture_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    char ret = 0;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &num_reads) == 0) {
        if (num_reads > 255) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", num_reads);
            return -EINVAL;
        }

        ret = cs_command_set_phone_posture(num_reads);
        if (ret == 0) {
            LOG_INFO("cs_press: set phone posture success %d, value:%d \n", ret, num_reads);
        } else {
            LOG_ERR("cs_press: set phone posture err %d\n", ret);
            return -EINVAL;
        }
    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_dac_scan_show(struct seq_file *m, void *v)
{
    char ret = 0;
    short dac_scan_data[FW_ONE_BLOCK_LENGTH_R] = {0};

    ret = cs_dynamic_register_dac_scan(dac_scan_data);
    if ((ret == 0) && (dac_scan_data[0] == 0xAA)) {
        seq_printf(m, "DAC SCAN Test success\n");
        seq_printf(m, "dac_scan_data(hex): %x %x %x %x %x\n", dac_scan_data[0], dac_scan_data[1],
		dac_scan_data[2], dac_scan_data[3], dac_scan_data[4]);
    } else {
        seq_printf(m, "DAC SCAN Test fail, ret: %d\n", ret);
        seq_printf(m, "dac_scan_data(hex): %x %x %x %x %x\n", dac_scan_data[0], dac_scan_data[1],
		dac_scan_data[2], dac_scan_data[3], dac_scan_data[4]);
    }
    return 0;

}
static int cs_proc_dac_scan_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_dac_scan_show, NULL);
}

static ssize_t cs_proc_cal_data_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    int i;
    short cal_data[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    char ret = 0;
    int read_count, retry_count;
   
    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析命令 */
    if (strcmp(cmd, "start") == 0) {
        /* 启动连续读取模式 */
        g_control_data.continuous_mode = true;
        LOG_DEBUG("cs_press: Starting continuous data reading...\n");

        /* 在后台线程中模拟连续读取 */
        i = 0;
        while (g_control_data.continuous_mode) {
            ret = cs_dynamic_register_cal_function_read(0xF4, cal_data);
            if(ret == 0){
                i++;
            }
            /* cs_press_delay_ms(10); */
        }
        LOG_DEBUG("cs_press: Continuous reading stopped. Total reads: %d\n", i);
    } else if (strcmp(cmd, "stop") == 0) {
        /* 停止连续读取模式 */
        if (g_control_data.continuous_mode) {
            g_control_data.continuous_mode = false;

            cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
            cs_press_iic_write(0xed, &temp_data, 1);
            cs_press_iic_write(0xec, &temp_data, 1);

            LOG_DEBUG("cs_press: Stop command received\n");
        } else {
            LOG_DEBUG("cs_press: Not in continuous mode, nothing to stop\n");
        }
    } else {
        /* 尝试解析为数字 */
        if (kstrtoint(cmd, 10, &num_reads) == 0) {
            if (num_reads == 1) {
                /* 单次读取 */
                LOG_DEBUG("cs_press: Single read:\n");
                cs_dynamic_register_cal_function_read(0xF4, cal_data);

                cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xed, &temp_data, 1);
                cs_press_iic_write(0xec, &temp_data, 1);

            } else if (num_reads > 1 && num_reads <= 10000) {
                /* 多次读取 */
                LOG_DEBUG("cs_press: Reading %d times:\n", num_reads);
                
                read_count = 0;
                retry_count = 0;
                while((read_count<num_reads) && (retry_count<READ_TIMEOUT)){
                    ret = cs_dynamic_register_cal_function_read(0xF4, cal_data);
                    if(ret == 0){
                        read_count++;
                        retry_count = 0;
                    }else{
                        retry_count++;
                    }
                }

                cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xed, &temp_data, 1);
                cs_press_iic_write(0xec, &temp_data, 1);

                LOG_DEBUG("cs_press: Completed %d reads\n", num_reads);
            } else {
                LOG_ERR("cs_press: Invalid read count: %d (1-10000 supported)\n", num_reads);
                return -EINVAL;
            }
        } else {
            LOG_ERR("cs_press: Unknown command: %s\n", cmd);
            return -EINVAL;
        }
    }

    return count;
}

static ssize_t cs_proc_dome_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    unsigned char config_param[AP_DOME_PARAMETER_BYTE_NUM] = {0};
    int ret;
    char input[NAME_MAX_LENS];
    char *buffer, *p, *token;
    unsigned int value;
    int i = 0;

    if (count >= sizeof(input))
        return -EINVAL;

    if (copy_from_user(input, buf, count))
        return -EFAULT;

    input[count] = '\0';

    /* 去除换行符 */
    if (input[count - 1] == '\n')
        input[count - 1] = '\0';

    buffer = kstrdup(input, GFP_KERNEL);
    if (!buffer)
        return -ENOMEM;

    p = buffer;

    /* 使用strsep分割字符串 */
    while ((token = strsep(&p, " ")) != NULL && i < 32) {
        if (token[0] == '\0')
            continue;

        if (kstrtouint(token, 0, &value) == 0 && value <= 255) {
            config_param[i++] = (unsigned char)value;
            printk(KERN_INFO "cs_press: %s -> %u\n", token, value);
        }
    }
    kfree(buffer);

    if (i != AP_DOME_PARAMETER_BYTE_NUM) {
        LOG_ERR("cs_press: parameter num err, %d\n", i);
        return -EINVAL;
    }

    ret = cs_command_set_dome_key(config_param);
    if (ret == 0) {
        LOG_INFO("cs_press: config dome key parameter success %d\n", ret);
    } else {
        LOG_ERR("cs_press: config dome key parameter err %d\n", ret);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_dome_read_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned short dome_state = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    cs_press_wakeup_iic();

    ret = cs_press_iic_read(AP_DOME_READ_REG, read_temp, 2);  /* read ready */
    if (ret == 0) {
        dome_state = (unsigned short)((read_temp[0] & 0xff) |
		    	               ((read_temp[1]<<8) & 0xff00));

        seq_printf(m, "read dome_state（hex）: %x \n", dome_state);
    } else {
        seq_printf(m, "read dome_state err, ret: %d\n", ret);
    }

    return 0;
}
static int cs_proc_dome_read_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_dome_read_show, NULL);
}

static ssize_t cs_proc_machine_temperature_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    char ret = 0;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &num_reads) == 0) {
        if ((num_reads > 128) || (num_reads < -128)) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", num_reads);
            return -EINVAL;
        }

        ret = cs_command_set_machine_temperature(num_reads);
        if (ret == 0) {
            LOG_INFO("cs_press: set machine temperature success %d, value:%d \n", ret, num_reads);
        } else {
            LOG_ERR("cs_press: set machine temperature err %d\n", ret);
            return -EINVAL;
        }
    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static ssize_t cs_proc_debug_int_mode_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int k_data = 0;
    unsigned char debug_int;
    char ret = 0;
    unsigned char temp_data_r = 0xFF;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &k_data) == 0) {
        if (k_data > 255) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", k_data);
            return -EINVAL;
        }
        debug_int = k_data;

        cs_press_wakeup_iic();
        cs_press_iic_write(0xBE, &debug_int, 1);  /* 写入指令 */
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
        ret = cs_press_iic_read(0xBE, &temp_data_r, 1);
        if ((ret == 0) && (temp_data_r == debug_int)) {
            LOG_INFO("cs_press: set debug_int value success %d, value:%d \n", ret, debug_int);
        } else {
            LOG_ERR("cs_press: set debug_int value err %d\n", ret);
            return -EINVAL;
        }
    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static ssize_t cs_proc_adjustable_dataswitch_0x24_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    unsigned char data_switch;
    char ret = 0;
    unsigned char temp_data_r = 0;
    int k_data = 0;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &k_data) == 0) {
        if (k_data > 255) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", k_data);
            return -EINVAL;
        }
        data_switch = k_data;

        cs_press_wakeup_iic();
        cs_press_iic_write(0xBF, &data_switch, 1);  /* 写入指令 */
        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
        ret = cs_press_iic_read(0xBF, &temp_data_r, 1);
        if ((ret == 0) && (temp_data_r == data_switch)) {
            LOG_INFO("cs_press: set data_switch value success %d, value:%d \n", ret, data_switch);
        } else {
            LOG_ERR("cs_press: set data_switch value err %d\n", ret);
            return -EINVAL;
        }
    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_ready_status_0x20_show(struct seq_file *m, void *v)
{
    char ret = 0;
    unsigned char ready_status = 0;

    cs_press_wakeup_iic();

    ret = cs_press_iic_read(0xC4, &ready_status, 1);  /* read ready */
    if (ret == 0) {

        seq_printf(m, "read ready_status（hex）: %x \n", ready_status);
    } else {
        seq_printf(m, "read ready_status err, ret: %d\n", ret);
    }

    return 0;
}
static int cs_proc_ready_status_0x20_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_ready_status_0x20_show, NULL);
}

static ssize_t cs_proc_machine_type_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    unsigned char machine_type;
    char ret = 0;
    int k_data = 0;
    unsigned char temp_data_w[2] = {0};
    unsigned char temp_data_r[2] = {0};
    unsigned char retry = RETRY_NUM;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析为数字 */
    if (kstrtoint(cmd, 10, &k_data) == 0) {
        if (k_data > 255) {
            LOG_ERR("cs_press:Parameter transmission error: %d\n", k_data);
            return -EINVAL;
        }
        machine_type = k_data;

        cs_press_wakeup_iic();
        cs_press_iic_write(0xC5, &machine_type, 1);  /* 写入指令 */

        temp_data_w[0] = 0xC5;
        temp_data_w[1] = 0x3B;
        cs_press_iic_write(0x01, temp_data_w, 2); /* 写入生效 */

        cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);

        do {
            ret = cs_press_iic_read(0x01, temp_data_r, 2);
            if ((ret == 0) && (temp_data_r[0] == 0) && (temp_data_r[1] == 0)) {
                LOG_DEBUG("write enable\n");
            } else {
                ret = -1;
                LOG_ERR("write no ready\n");
            }
            cs_press_delay_ms(DEBUG_MODE_DELAY_TIME);
        } while ((ret != 0) && (retry--));

        temp_data_r[0] = 0xFF;
        ret = cs_press_iic_read(0xC5, temp_data_r, 1);  /* 测试是否写入成功 */
        if ((ret == 0) && (temp_data_r[0] == machine_type)) {
            LOG_INFO("cs_press: set machine_type value success %d, value:%d \n", ret, machine_type);
        } else {
            LOG_ERR("cs_press: set machine_type value err %d\n", ret);
            return -EINVAL;
        }

    } else {
        LOG_ERR("cs_press: Unknown command: %s\n", cmd);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_speed_cycle_count_show(struct seq_file *m, void *v)
{
    char ret = 0;
    long cycle_count[2] = {0};
    int i;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};

    cs_press_wakeup_iic();
 
    ret = cs_press_iic_read(0xC6, read_temp, 8);  /* read ready */
    if (ret == 0) {
        for (i = 0; i < 2; i++) {
            cycle_count[i] = ((long)(read_temp[4*i+0] & 0xff) |
                    		    	        (long)((read_temp[4*i+1]<<8) & 0xff00) |
                                                (long)((read_temp[4*i+2]<<16) & 0xff0000) |
                                                (long)((read_temp[4*i+3]<<24) & 0xff000000));
        }                                                
        seq_printf(m, "lowspeed cycle count: %ld, highspeed cycle count: %ld\n", cycle_count[0], cycle_count[1]);

    } else {
        seq_printf(m, "read cycle count err, ret: %d\n", ret);
    }

    return 0;
}
static int cs_proc_speed_cycle_count_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_speed_cycle_count_show, NULL);
}

static int cs_proc_calibration_factor_default_show(struct seq_file *m, void *v)
{
    char ret = 0;
    short calibration_factor_default[AFE_USE_CH] = {0};
    int i;

    cs_press_wakeup_iic();

    ret = cs_static_register_calibration_factor_default(calibration_factor_default);
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            seq_printf(m, "calibration_factor_default[%d]: %d\n", i, calibration_factor_default[i]);
        }
    } else {
        seq_printf(m, "read calibration_factor_default err, ret: %d\n", ret);
    }
    return 0;
}
static int cs_proc_calibration_factor_default_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_calibration_factor_default_show, NULL);
}

static ssize_t cs_proc_calibration_factor_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    long calibration_factor[AFE_USE_CH] = {0};
    int ret;
    char input[NAME_MAX_LENS];
    char *buffer, *p, *token;
    long value;
    int i = 0;

    if (count >= sizeof(input))
        return -EINVAL;

    if (copy_from_user(input, buf, count))
        return -EFAULT;

    input[count] = '\0';

    /* 去除换行符 */
    if (input[count - 1] == '\n')
        input[count - 1] = '\0';

    buffer = kstrdup(input, GFP_KERNEL);
    if (!buffer)
        return -ENOMEM;

    p = buffer;

    /* 使用strsep分割字符串 */
    while ((token = strsep(&p, " ")) != NULL && i < AFE_USE_CH) {
        if (token[0] == '\0')
            continue;

        if (kstrtol(token, 0, &value) == 0) {
            calibration_factor[i++] = value;
            printk(KERN_INFO "cs_press: %s -> %ld\n", token, value);
        }
    }
    kfree(buffer);

    if (i != AFE_USE_CH) {
        LOG_ERR("cs_press: calibration_factor num err, %d\n", i);
        return -EINVAL;
    }

    /*
     * 应用调用写校准系数接口，建议配合读取接口，
     * 验证回读的是否与写入的一样
     */
    ret = cs_dynamic_register_write_calibration_factor(calibration_factor);
    if (ret == 0) {
        LOG_INFO("cs_press: write calibration factor success %d\n", ret);
    } else {
        LOG_ERR("cs_press: write calibration factor err %d\n", ret);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_read_calibration_factor_show(struct seq_file *m, void *v)
{
    char ret = 0;
    long calibration_factor[AFE_USE_CH] = {0};
    int i;

    ret = cs_dynamic_register_read_calibration_factor(calibration_factor);
    if (ret == 0) {
        for (i = 0; i < AFE_USE_CH; i++) {
            seq_printf(m, "read calibration factor[%d]: %ld \n", i, calibration_factor[i]);
        }
    } else {
        seq_printf(m, "read calibration factor err, ret: %d\n", ret);
    }
    return 0;
}
static int cs_proc_read_calibration_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_read_calibration_factor_show, NULL);
}

static ssize_t cs_proc_calibration_template_write(struct file *file,
    const char __user *buf, size_t count, loff_t *offset)
{
    unsigned char calibration_template[AP_CAL_TEMPLATE_BYTE_NUM] = {0};  /* 固定字节留在栈上安全 */
    char *tmp_buf, *p, *token;
    int ret, i = 0;

    /* 适度保护输入长度，避免 kmalloc 太大 */
    if (count == 0 || count > 4096)
        return -EINVAL;

    tmp_buf = kmalloc(count + 1, GFP_KERNEL);
    if (!tmp_buf)
        return -ENOMEM;

    if (copy_from_user(tmp_buf, buf, count)) {
        kfree(tmp_buf);
        return -EFAULT;
    }

    tmp_buf[count] = '\0';
    if (tmp_buf[count - 1] == '\n')
        tmp_buf[count - 1] = '\0';

    p = tmp_buf;
    while ((token = strsep(&p, " ")) != NULL && i < AP_CAL_TEMPLATE_BYTE_NUM) {
        unsigned char val;

        if (token[0] == '\0')
            continue;

        ret = kstrtou8(token, 0, &val);
        if (ret < 0) {
            pr_err("cs_press: invalid template value '%s'\n", token);
            kfree(tmp_buf);
            return -EINVAL;
        }
        calibration_template[i++] = val;
        pr_debug("cs_press: template[%d] = %u\n", i - 1, val);
    }
    kfree(tmp_buf);

    if (i != AP_CAL_TEMPLATE_BYTE_NUM) {
        pr_err("cs_press: template count %d, expect\n", i);
        return -EINVAL;
    }

    ret = cs_dynamic_register_write_calibration_template(calibration_template);
    if (ret == 0)
        pr_info("cs_press: write calibration template success, byte_num: %d\n", AP_CAL_TEMPLATE_BYTE_NUM);
    else {
        pr_err("cs_press: write calibration template err %d\n", ret);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_read_calibration_template_show(struct seq_file *m, void *v)  /*示例读取数据包号为1*/
{
    char ret = 0;
    unsigned char calibration_template[AP_CAL_TEMPLATE_BYTE_NUM] = {0};
    int i;

    ret = cs_dynamic_register_read_calibration_template(calibration_template, AP_CAL_TEMPLATE_DATA_NO, 0x39);
    if (ret == 0) {

        seq_printf(m, "read calibration template byte_num:%d, No.[%d]: \n", AP_CAL_TEMPLATE_BYTE_NUM, AP_CAL_TEMPLATE_DATA_NO);
        for (i = 0; i < AP_CAL_TEMPLATE_BYTE_NUM; i++) {
            seq_printf(m, "%d,", calibration_template[i]);
        }
        seq_printf(m, "\r\n");
    } else {
        seq_printf(m, "read calibration template byte_num:%d, No.[%d] err, ret:%d \n", AP_CAL_TEMPLATE_BYTE_NUM, AP_CAL_TEMPLATE_DATA_NO, ret);
    }
    return 0;
}
static int cs_proc_read_calibration_template_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_read_calibration_template_show, NULL);
}

static int cs_proc_read_calibration_template_default_show(struct seq_file *m, void *v)  /*示例读取数据包号为1*/
{
    char ret = 0;
    unsigned char calibration_template_default[AP_CAL_TEMPLATE_BYTE_NUM] = {0};
    int i;

    ret = cs_dynamic_register_read_calibration_template(calibration_template_default, AP_CAL_TEMPLATE_DATA_NO, 0x40);
    if (ret == 0) {

        seq_printf(m, "read calibration template default byte_num:%d, No.[%d]: \n", AP_CAL_TEMPLATE_BYTE_NUM, AP_CAL_TEMPLATE_DATA_NO);
        for (i = 0; i < AP_CAL_TEMPLATE_BYTE_NUM; i++) {
            seq_printf(m, "%d,", calibration_template_default[i]);
        }
        seq_printf(m, "\r\n");
    } else {
        seq_printf(m, "read calibration template byte_num:%d, No.[%d] err, ret:%d \n", AP_CAL_TEMPLATE_BYTE_NUM, AP_CAL_TEMPLATE_DATA_NO, ret);
    }
    return 0;
}
static int cs_proc_read_calibration_template_default_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_read_calibration_template_default_show, NULL);
}

static ssize_t cs_proc_tkadc_data_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    int i;
    short tkadc_data[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    char ret = 0;
    int read_count, retry_count;
    
    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析命令 */
    if (strcmp(cmd, "start") == 0) {
        /* 启动连续读取模式 */
        g_control_data.continuous_mode = true;
        LOG_DEBUG("cs_press: Starting continuous data reading...\n");

        /* 在后台线程中模拟连续读取 */
        i = 0;
        while (g_control_data.continuous_mode) {
            ret = cs_dynamic_register_cal_function_read(0x16, tkadc_data);
            if(ret == 0){
                i++;
            }
            /* cs_press_delay_ms(10); */
        }
        LOG_DEBUG("cs_press: Continuous reading stopped. Total reads: %d\n", i);
    } else if (strcmp(cmd, "stop") == 0) {
        /* 停止连续读取模式 */
        if (g_control_data.continuous_mode) {
            g_control_data.continuous_mode = false;

            cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
            cs_press_iic_write(0xed, &temp_data, 1);
            cs_press_iic_write(0xec, &temp_data, 1);

            LOG_DEBUG("cs_press: Stop command received\n");
        } else {
            LOG_DEBUG("cs_press: Not in continuous mode, nothing to stop\n");
        }
    } else {
        /* 尝试解析为数字 */
        if (kstrtoint(cmd, 10, &num_reads) == 0) {
            if (num_reads == 1) {
                /* 单次读取 */
                LOG_DEBUG("cs_press: Single read:\n");
                cs_dynamic_register_cal_function_read(0x16, tkadc_data);

                cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xed, &temp_data, 1);
                cs_press_iic_write(0xec, &temp_data, 1);

            } else if (num_reads > 1 && num_reads <= 10000) {
                /* 多次读取 */
                LOG_DEBUG("cs_press: Reading %d times:\n", num_reads);
                
                read_count = 0;
                retry_count = 0;
                while((read_count<num_reads) && (retry_count<READ_TIMEOUT)){
                    ret = cs_dynamic_register_cal_function_read(0x16, tkadc_data);
                    if(ret == 0){
                        read_count++;
                        retry_count = 0;
                    }else{
                        retry_count++;
                    }
                }
                cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xed, &temp_data, 1);
                cs_press_iic_write(0xec, &temp_data, 1);

                LOG_DEBUG("cs_press: Completed %d reads\n", num_reads);
            } else {
                LOG_ERR("cs_press: Invalid read count: %d (1-10000 supported)\n", num_reads);
                return -EINVAL;
            }
        } else {
            LOG_ERR("cs_press: Unknown command: %s\n", cmd);
            return -EINVAL;
        }
    }
    return count;
}

static ssize_t cs_proc_tk_rawdata_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    char cmd[32];
    int num_reads;
    int i;
    short tk_rawdata[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    char ret = 0;
    int read_count, retry_count;

    if (count >= sizeof(cmd)) {
        return -EINVAL;
    }

    if (copy_from_user(cmd, buf, count)) {
        return -EFAULT;
    }

    cmd[count] = '\0';

    /* 去除换行符 */
    if (cmd[count - 1] == '\n') {
        cmd[count - 1] = '\0';
    }

    /* 解析命令 */
    if (strcmp(cmd, "start") == 0) {
        /* 启动连续读取模式 */
        g_control_data.continuous_mode = true;
        LOG_DEBUG("cs_press: Starting continuous data reading...\n");

        /* 在后台线程中模拟连续读取 */
        i = 0;
        while (g_control_data.continuous_mode) {
            ret = cs_dynamic_register_cal_function_read(0x17, tk_rawdata);
            if(ret == 0){
                i++;
            }
            /* cs_press_delay_ms(10); */
        }

        LOG_DEBUG("cs_press: Continuous reading stopped. Total reads: %d\n", i);
    } else if (strcmp(cmd, "stop") == 0) {
        /* 停止连续读取模式 */
        if (g_control_data.continuous_mode) {
            g_control_data.continuous_mode = false;

            cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
            cs_press_iic_write(0xed, &temp_data, 1);
            cs_press_iic_write(0xec, &temp_data, 1);

            LOG_DEBUG("cs_press: Stop command received\n");
        } else {
            LOG_DEBUG("cs_press: Not in continuous mode, nothing to stop\n");
        }
    } else {
        /* 尝试解析为数字 */
        if (kstrtoint(cmd, 10, &num_reads) == 0) {
            if (num_reads == 1) {
                /* 单次读取 */
                LOG_DEBUG("cs_press: Single read:\n");
                cs_dynamic_register_cal_function_read(0x17, tk_rawdata);

                cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xed, &temp_data, 1);
                cs_press_iic_write(0xec, &temp_data, 1);

            } else if (num_reads > 1 && num_reads <= 10000) {
                /* 多次读取 */
                LOG_DEBUG("cs_press: Reading %d times:\n", num_reads);
                
                read_count = 0;
                retry_count = 0;
                while((read_count<num_reads) && (retry_count<READ_TIMEOUT)){
                    ret = cs_dynamic_register_cal_function_read(0x17, tk_rawdata);
                    if(ret == 0){
                        read_count++;
                        retry_count = 0;
                    }else{
                        retry_count++;
                    }
                }

                cal_state_driver = E_STATE_DRIVER_START;  /* 初始化状态 */
                cs_press_iic_write(0xed, &temp_data, 1);
                cs_press_iic_write(0xec, &temp_data, 1);

                LOG_DEBUG("cs_press: Completed %d reads\n", num_reads);
            } else {
                LOG_ERR("cs_press: Invalid read count: %d (1-10000 supported)\n", num_reads);
                return -EINVAL;
            }
        } else {
            LOG_ERR("cs_press: Unknown command: %s\n", cmd);
            return -EINVAL;
        }
    }

    return count;
}

static int cs_proc_basecap_data_show(struct seq_file *m, void *v)
{
    char ret = 0;
    long basecap_data[CAP_USE_CH] = {0};
    int i;

    ret = cs_dynamic_basecap_data_read(basecap_data);
    if (ret == 0) {
        for (i = 0; i < CAP_USE_CH; i++) {
            seq_printf(m, "read basecap data[%d]: %ld \n", i, basecap_data[i]);
        }
    } else {
        seq_printf(m, "read basecap data err, ret: %d\n", ret);
    }
    return 0;
}

static int cs_proc_basecap_data_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_basecap_data_show, NULL);
}

static int cs_proc_cap_detection_show(struct seq_file *m, void *v)
{
    char ret = 0;
    short cap_detection[30] = {0};
    int i;

    ret = cs_dynamic_cap_detection_read(cap_detection);
    if (ret == 0) {
        seq_printf(m, "cap detection test success, result: %d \n", cap_detection[0]);
    } else {
        seq_printf(m, "cap detection test fail, result:%d, ret: %d\n", cap_detection[0], ret);
    }

    for (i = 0; i < CAP_USE_CH; i++) {
        seq_printf(m, "read cap detection[%d]: %d \n", i, cap_detection[i+1]);
    }

    return 0;
}
static int cs_proc_cap_detection_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_cap_detection_show, NULL);
}

static int cs_proc_cap_calibration_factor_show(struct seq_file *m, void *v)
{
    char ret = 0;
    short cap_calibration_factor[CAP_USE_CH] = {0};
    int i;

    cs_press_wakeup_iic();

    ret = cs_static_register_cap_calibration_factor(cap_calibration_factor);
    if (ret == 0) {
        for (i = 0; i < CAP_USE_CH; i++) {
            seq_printf(m, "read cap calibration factor[%d]: %d \n", i, cap_calibration_factor[i]);
        }
    } else {
        seq_printf(m, "read cap calibration factor err, ret: %d\n", ret);
    }
    return 0;
}

static int cs_proc_cap_calibration_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_cap_calibration_factor_show, NULL);
}

static int cs_proc_cap_edge_calibration_data_show(struct seq_file *m, void *v)
{
    char ret = 0;
    short cap_edge_calibration_data[CAP_USE_CH] = {0};

    cs_press_wakeup_iic();

    ret = cs_static_register_cap_edge_calibration_data(cap_edge_calibration_data);
    if (ret == 0) {
        seq_printf(m, "read cap edge calibration data: %d,%d,%d,%d,%d,%d\n",
		cap_edge_calibration_data[0],cap_edge_calibration_data[1],cap_edge_calibration_data[2],
        cap_edge_calibration_data[3],cap_edge_calibration_data[4],cap_edge_calibration_data[5]);
    } else {
        seq_printf(m, "read cap edge calibration data err, ret: %d\n", ret);
    }
    return 0;
}

static int cs_proc_cap_edge_calibration_data_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_cap_edge_calibration_data_show, NULL);
}

static int cs_proc_get_dynamic_register_0x24_show(struct seq_file *m,void *v)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    unsigned char retry = 100;
    short dynamic_register_data = 0;
    char dynamic_data_out[500] = {0};
    int pln = 0;
    
    temp_data = 0x24;
    ret = cs_press_iic_write(0xf6, &temp_data, 1);
    if(ret != 0){
        /* iic写入失败 */
        seq_printf(m, "iic write 0xf6 0x24 error...\r\n");
    }
    temp_data = 0;
    ret = cs_press_iic_write(0xf7, &temp_data, 1);
    if(ret != 0){
        /* iic写入失败 */
        seq_printf(m, "iic write 0xf7 error...\r\n");
    }

    do{
        ret = cs_press_iic_read(0xf7, &byte_num, 1);
        if(ret != 0){
            /* iic读取失败 */
            seq_printf(m, "iic read 0xf7 error...\r\n");
        }else{
            if(byte_num >= 2){
                ret = cs_press_iic_read(0xf8, read_temp, byte_num);
                if(ret != 0){
                    /* iic读取失败 */
                    seq_printf(m, "iic read 0xf8 error...\r\n");
                }else{

                    checksum = cal_check_sum(read_temp,byte_num-2);  /*计算校验和*/
                    if(checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) | 
                        read_temp[byte_num-2])){
                        for(i=0;i<(byte_num-2)/2;i++){
                            dynamic_register_data = ((short)(read_temp[2*i+0] & 0xff) | 
                                                    (short)((read_temp[2*i+1]<<8) & 0xff00));
                            pln += sprintf(dynamic_data_out+pln, "%d,", dynamic_register_data);
                        }
                        seq_printf(m, "%s\r\n", dynamic_data_out);

                    }else{
                        ret = -1;
                        /* checksum校验失败 */
                        seq_printf(m, "check error...\r\n");
                    }
                }
            }else{
                ret = -1;
                /* 数据not readay */
                /* LOG_ERR("data not readay...\r\n");*/
            }
        }
        
        if(ret != 0){
            usleep_range(1000, 1500);
        }
        
    }while((ret!=0)&&(retry--));

    if(ret != 0){
        seq_printf(m, "ready num read timeout\n");
    }

    temp_data = 0;
    cs_press_iic_write(0xf6, &temp_data, 1);
    cs_press_iic_write(0xf7, &temp_data, 1);

    return 0;
}

static int cs_proc_get_dynamic_register_0x24_open(struct inode *inode, struct file *filp)
{
    if(filp == NULL){
        LOG_ERR("filp is null\n");
        return -1;
    }
    return single_open(filp,cs_proc_get_dynamic_register_0x24_show,NULL);
}

static int cs_proc_get_dynamic_register_0x20_show(struct seq_file *m,void *v)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    unsigned char retry = 100;
    short dynamic_register_data = 0;
    char dynamic_data_out[500] = {0};
    int pln = 0;
    
    temp_data = 0x20;
    ret = cs_press_iic_write(0xf6, &temp_data, 1);
    if(ret != 0){
        /* iic写入失败 */
        seq_printf(m, "iic write 0xf6 0x20 error...\r\n");
    }
    temp_data = 0;
    ret = cs_press_iic_write(0xf7, &temp_data, 1);
    if(ret != 0){
        /* iic写入失败 */
        seq_printf(m, "iic write 0xf7 error...\r\n");
    }

    do{
        ret = cs_press_iic_read(0xf7, &byte_num, 1);
        if(ret != 0){
            /* iic读取失败 */
            seq_printf(m, "iic read 0xf7 error...\r\n");
        }else{
            if(byte_num >= 2){
                ret = cs_press_iic_read(0xf8, read_temp, byte_num);
                if(ret != 0){
                    /* iic读取失败 */
                    seq_printf(m, "iic read 0xf8 error...\r\n");
                }else{

                    checksum = cal_check_sum(read_temp,byte_num-2);  /*计算校验和*/
                    if(checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) | 
                        read_temp[byte_num-2])){
                        for(i=0;i<(byte_num-2)/2;i++){
                            dynamic_register_data = ((short)(read_temp[2*i+0] & 0xff) | 
                                                    (short)((read_temp[2*i+1]<<8) & 0xff00));
                            pln += sprintf(dynamic_data_out+pln, "%d,", dynamic_register_data);
                        }
                        seq_printf(m, "%s\r\n", dynamic_data_out);

                    }else{
                        ret = -1;
                        /* checksum校验失败 */
                        seq_printf(m, "check error...\r\n");
                    }
                }
            }else{
                ret = -1;
                /* 数据not readay */
                /* LOG_ERR("data not readay...\r\n");*/
            }
        }
        
        if(ret != 0){
            usleep_range(1000, 1500);
        }
        
    }while((ret!=0)&&(retry--));

    if(ret != 0){
        seq_printf(m, "ready num read timeout\n");
    }

    temp_data = 0;
    cs_press_iic_write(0xf6, &temp_data, 1);
    cs_press_iic_write(0xf7, &temp_data, 1);

    return 0;
}

static int cs_proc_get_dynamic_register_0x20_open(struct inode *inode, struct file *filp)
{
    if(filp == NULL){
        LOG_ERR("filp is null\n");
        return -1;
    }
    return single_open(filp,cs_proc_get_dynamic_register_0x20_show,NULL);
}

static int cs_proc_get_dynamic_register_0xF4_show(struct seq_file *m,void *v)
{
    char ret = 0;
    unsigned char i = 0;
    signed short int checksum = 0;
    unsigned char read_temp[FW_ONE_BLOCK_LENGTH_R] = {0};
    unsigned char temp_data = 0;
    unsigned char byte_num;
    unsigned char retry = 100;
    short dynamic_register_data = 0;
    char dynamic_data_out[500] = {0};
    int pln = 0;

    temp_data = 0xF4;
    ret = cs_press_iic_write(0xec, &temp_data, 1);
    if(ret != 0){
        /* iic写入失败 */
        seq_printf(m, "iic write 0xec 0xf4 error...\r\n");
    }
    temp_data = 0;
    ret = cs_press_iic_write(0xed, &temp_data, 1);
    if(ret != 0){
        /* iic写入失败 */
        seq_printf(m, "iic write 0xed error...\r\n");
    }

    do{
        ret = cs_press_iic_read(0xed, &byte_num, 1);
        if(ret != 0){
            /* iic读取失败 */
            seq_printf(m, "iic read 0xed error...\r\n");
        }else{
            if(byte_num >= 2){
                ret = cs_press_iic_read(0xee, read_temp, byte_num);
                if(ret != 0){
                    /* iic读取失败 */
                    seq_printf(m, "iic read 0xee error...\r\n");
                }else{

                    checksum = cal_check_sum(read_temp,byte_num-2);  /*计算校验和*/
                    if(checksum == (signed short int)(((read_temp[byte_num-1]<<8)&0xff00) | 
                        read_temp[byte_num-2])){
                        for(i=0;i<(byte_num-2)/2;i++){
                            dynamic_register_data = ((short)(read_temp[2*i+0] & 0xff) | 
                                                    (short)((read_temp[2*i+1]<<8) & 0xff00));
                            pln += sprintf(dynamic_data_out+pln, "%d,", dynamic_register_data);
                        }
                        seq_printf(m, "%s\r\n", dynamic_data_out);

                    }else{
                        ret = -1;
                        /* checksum校验失败 */
                        seq_printf(m, "check error...\r\n");
                    }
                }
            }else{
                ret = -1;
                /* 数据not readay */
                /* LOG_ERR("data not readay...\r\n");*/
            }
        }
        
        if(ret != 0){
            /* msleep(1); */
            usleep_range(1000, 1500);
        }
        
    }while((ret!=0)&&(retry--));

    if(ret != 0){
        seq_printf(m, "ready num read timeout\n");
    }

    temp_data = 0;
    cs_press_iic_write(0xec, &temp_data, 1);
    cs_press_iic_write(0xed, &temp_data, 1);

    return 0;
}

static int cs_proc_get_dynamic_register_0xF4_open(struct inode *inode, struct file *filp)
{
    if(filp == NULL){
        return -1;
    }
    return single_open(filp, cs_proc_get_dynamic_register_0xF4_show, NULL);
}

static ssize_t cs_proc_cap_calibration_factor_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    long calibration_factor[CAP_USE_CH] = {0};
    int ret;
    char input[NAME_MAX_LENS];
    char *buffer, *p, *token;
    long value;
    int i = 0;

    if (count >= sizeof(input))
        return -EINVAL;

    if (copy_from_user(input, buf, count))
        return -EFAULT;

    input[count] = '\0';

    /* 去除换行符 */
    if (input[count - 1] == '\n')
        input[count - 1] = '\0';

    buffer = kstrdup(input, GFP_KERNEL);
    if (!buffer)
        return -ENOMEM;

    p = buffer;

    /* 使用strsep分割字符串 */
    while ((token = strsep(&p, " ")) != NULL && i < CAP_USE_CH) {
        if (token[0] == '\0')
            continue;

        if (kstrtol(token, 0, &value) == 0) {
            calibration_factor[i++] = value;
            printk(KERN_INFO "cs_press: %s -> %ld\n", token, value);
        }
    }
    kfree(buffer);

    if (i != CAP_USE_CH) {
        LOG_ERR("cs_press: calibration_factor num err, %d\n", i);
        return -EINVAL;
    }

    /*
     * 应用调用写校准系数接口，建议配合读取接口，
     * 验证回读的是否与写入的一样
     */
    ret = cs_dynamic_register_write_cap_calibration_factor(calibration_factor, 0x32);
    if (ret == 0) {
        LOG_INFO("cs_press: write cap calibration factor success %d\n", ret);
    } else {
        LOG_ERR("cs_press: write cap calibration factor err %d\n", ret);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_read_cap_calibration_factor_show(struct seq_file *m, void *v)
{
    char ret = 0;
    long calibration_factor[CAP_USE_CH] = {0};
    int i;

    ret = cs_dynamic_register_read_cap_calibration_factor(calibration_factor, 0x33);
    if (ret == 0) {
        for (i = 0; i < CAP_USE_CH; i++) {
            seq_printf(m, "read cap calibration factor[%d]: %ld \n", i, calibration_factor[i]);
        }
    } else {
        seq_printf(m, "read cap calibration factor err, ret: %d\n", ret);
    }
    return 0;
}

static int cs_proc_read_cap_calibration_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_read_cap_calibration_factor_show, NULL);
}

static ssize_t cs_proc_edgecap_calibration_factor_write(struct file *file, const char __user *buf,
    size_t count, loff_t *offset)
{
    long calibration_factor[CAP_USE_CH] = {0};
    int ret;
    char input[NAME_MAX_LENS];
    char *buffer, *p, *token;
    long value;
    int i = 0;

    if (count >= sizeof(input))
        return -EINVAL;

    if (copy_from_user(input, buf, count))
        return -EFAULT;

    input[count] = '\0';

    /* 去除换行符 */
    if (input[count - 1] == '\n')
        input[count - 1] = '\0';

    buffer = kstrdup(input, GFP_KERNEL);
    if (!buffer)
        return -ENOMEM;

    p = buffer;

    /* 使用strsep分割字符串 */
    while ((token = strsep(&p, " ")) != NULL && i < CAP_USE_CH) {
        if (token[0] == '\0')
            continue;

        if (kstrtol(token, 0, &value) == 0) {
            calibration_factor[i++] = value;
            printk(KERN_INFO "cs_press: %s -> %ld\n", token, value);
        }
    }
    kfree(buffer);

    if (i != CAP_USE_CH) {
        LOG_ERR("cs_press: calibration_factor num err, %d\n", i);
        return -EINVAL;
    }

    /*
     * 应用调用写校准系数接口，建议配合读取接口，
     * 验证回读的是否与写入的一样
     */
    ret = cs_dynamic_register_write_cap_calibration_factor(calibration_factor, 0x34);
    if (ret == 0) {
        LOG_INFO("cs_press: write edgecap calibration factor success %d\n", ret);
    } else {
        LOG_ERR("cs_press: write edgecap calibration factor err %d\n", ret);
        return -EINVAL;
    }

    return count;
}

static int cs_proc_read_edgecap_calibration_factor_show(struct seq_file *m, void *v)
{
    char ret = 0;
    long calibration_factor[CAP_USE_CH] = {0};
    int i;

    ret = cs_dynamic_register_read_cap_calibration_factor(calibration_factor, 0x35);
    if (ret == 0) {
        for (i = 0; i < CAP_USE_CH; i++) {
            seq_printf(m, "read edgecap calibration factor[%d]: %ld \n", i, calibration_factor[i]);
        }
    } else {
        seq_printf(m, "read edgecap calibration factor err, ret: %d\n", ret);
    }
    return 0;
}

static int cs_proc_read_edgecap_calibration_factor_open(struct inode *inode, struct file *filp)
{
    if (filp == NULL) {
        return -1;
    }
    return single_open(filp, cs_proc_read_edgecap_calibration_factor_show, NULL);
}
/**
 * @brief    dts parse
 * @param
 * @retval
 */
int cs_parse_dts(struct i2c_client *pdev)
{
    int ret = -1;
    struct regulator *power_3v3 = NULL;

#ifdef INT_SET_EN
    cs_press_irq_gpio = of_get_named_gpio((pdev->dev).of_node, "irq-gpio", 0);
    if (!gpio_is_valid(cs_press_irq_gpio)) {
        dev_err(&pdev->dev, "cs_press request_irq IRQ fail");
    } else {
        ret = gpio_request(cs_press_irq_gpio, "irq-gpio");
        if (ret) {
            dev_err(&pdev->dev, "cspress request_irq IRQ fail !,ret=%d.\n", ret);
        }
        ret = gpio_direction_input(cs_press_irq_gpio);
        msleep(50);
        cs_press_irq_num = gpio_to_irq(cs_press_irq_gpio);
        ret = request_irq(cs_press_irq_num,
          (irq_handler_t)cs_press_interrupt_handler,
          IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
          "CS_PRESS-eint", g_cs_press.device_irq);
        if (ret > 0) {
            ret = -1;
            dev_err(&pdev->dev, "cs_press request_irq IRQ fail !,ret=%d.\n", ret);
        }
    }
#endif
    g_cs_press.rst_gpio = of_get_named_gpio((pdev->dev).of_node, "rst-gpio", 0);
    if (!gpio_is_valid(g_cs_press.rst_gpio)) {
        dev_err(&pdev->dev, "cs_press rst-gpio fail");
    } else {
        ret = gpio_request(g_cs_press.rst_gpio, "rst-gpio");
        if (ret) {
            dev_err(&pdev->dev, "cs_press request rst fail !,ret=%d.\n", ret);
        }
        ret = gpio_direction_output(g_cs_press.rst_gpio, 0);
        msleep(50);
        gpio_set_value(g_cs_press.rst_gpio, 0);
    }
#if 0
    g_cs_press.power_gpio = of_get_named_gpio((pdev->dev).of_node, "power-gpio", 0);
    if (!gpio_is_valid(g_cs_press.power_gpio)) {
        dev_err(&pdev->dev, "cs_press power-gpio fail");
    } else {
        ret = gpio_request(g_cs_press.power_gpio, "power-gpio");
            if (ret) {
                dev_err(&pdev->dev, "cs_press request power-gpio fail !,ret=%d.\n", ret);
            }
            ret = gpio_direction_output(g_cs_press.power_gpio, 0);
            msleep(50);
        gpio_set_value(g_cs_press.power_gpio, 1);
    }
#endif

    power_3v3 = regulator_get(&pdev->dev, "vdd");
    if (power_3v3 != NULL) {
        dev_err(&pdev->dev, "%s:power_3v3 is not NULL\n", __func__);
        ret = regulator_enable(power_3v3);
        if (ret)
            dev_err(&pdev->dev, "%s: power_3v3 enable fail\n", __func__);
    } else {
            dev_err(&pdev->dev, "%s: power_3v3 is NULL\n", __func__);
    }
    LOG_ERR("end---\n");
    return 0;
}

/**
 * @brief    free resource from dts info
 * @param
 * @retval 0:success, -1: fail
 */
void cs_unregister_dts(void)
{
    /* GPIO unregister */
    if (gpio_is_valid(g_cs_press.rst_gpio)) {
        gpio_free(g_cs_press.rst_gpio);
        LOG_DEBUG("reset gpio free\n");
    }
    #ifdef INT_SET_EN
    if (gpio_is_valid(cs_press_irq_gpio)) {
        free_irq(cs_press_irq_num, g_cs_press.device_irq);
        gpio_free(cs_press_irq_gpio);
        LOG_DEBUG("irq gpio free\n");
        g_cs_press.device_irq = NULL;
    }
    #endif
}

static const char proc_list[PROC_FOPS_NUM][PROC_NAME_LEN] = {
    "read_fw_version",
    "read_boot_version",
    "fw_update_file",
    "rw_reg",
    "cs_iic_test",
    "read_dynamic_register_0xF4",
    "read_cali_coef",
    "read_dynamic_register_0x24",
    "read_dynamic_register_0x20",
    "read_adc_to_uV_factor",
    "read_dac_to_uV_factor",
    "read_sensor_offset",
    "read_temperature_value",
    "read_sensor_detection",
    "command_enter_inner",
    "command_exit_inner",
    "command_enter_factor",
    "command_exit_factor",
    "read_event_interaction_polling",
    "read_event_interaction_interrupt",
    "write_switch_key_mode",
    "write_switch_period",
    "write_algorithm_parameter",
    "read_cpuid_pdid",
    "read_chipmodel",
    "command_soft_reset",
    "command_rst_register_read",
    "command_rst_register_clear",
    "command_wdt_reset",
    "write_phone_posture",
    "read_dac_scan",
    "read_cal_data",
    "write_dome_key",
    "read_dome_state",
    "write_machine_temperature",
    "write_debug_int_mode",
    "write_adjustable_dataswitch_0x24",
    "read_ready_status_0x20",
    "write_machine_type",
    "read_speed_cycle_count_register",
    "read_calibration_factor_default",
    "write_calibration_factor",
    "read_calibration_factor",
    "write_calibration_template",
    "read_calibration_template",
    "read_calibration_template_default",
    "read_tkadc_data",
    "read_tk_rawdata",
    "read_basecap_data",
    "read_cap_detection",
    "read_cap_cali_coef",
    "read_edgecap_cali_coef",
    "write_cap_calibration_factor",
    "read_cap_calibration_factor",
    "write_edgecap_calibration_factor",
    "read_edgecap_calibration_factor",
};

#ifndef KERNEL_4_1_5
static const struct proc_ops proc_fops[PROC_FOPS_NUM] = {
#else
static const struct file_operations proc_fops[PROC_FOPS_NUM] = {
#endif
    FOPS_ARRAY(cs_proc_fw_info_open, NULL),    /* fw_info */
    FOPS_ARRAY(cs_proc_read_boot_version_open, cs_proc_write), /* read boot version */
    FOPS_ARRAY(cs_proc_open, cs_proc_fw_file_update_write),  /* update */
    FOPS_ARRAY(cs_proc_rw_reg_open, cs_proc_rw_reg_write),   /* rw_reg */
    FOPS_ARRAY(cs_proc_open, cs_proc_iic_rw_test_write),    /* IIC read write test */
    FOPS_ARRAY(cs_proc_get_dynamic_register_0xF4_open, NULL),
    FOPS_ARRAY(cs_proc_calicoef_open, NULL),
    FOPS_ARRAY(cs_proc_get_dynamic_register_0x24_open, NULL),
    FOPS_ARRAY(cs_proc_get_dynamic_register_0x20_open, NULL),
    FOPS_ARRAY(cs_proc_adctouV_factor_open, NULL),
    FOPS_ARRAY(cs_proc_dactouV_factor_open, NULL),
    FOPS_ARRAY(cs_proc_sensor_offset_open, NULL),
    FOPS_ARRAY(cs_proc_temperature_value_open, NULL),
    FOPS_ARRAY(cs_proc_sensor_detection_open, NULL),
    FOPS_ARRAY(cs_proc_enter_inner_open, NULL),
    FOPS_ARRAY(cs_proc_exit_inner_open, NULL),
    FOPS_ARRAY(cs_proc_enter_factor_open, NULL),
    FOPS_ARRAY(cs_proc_exit_factor_open, NULL),
    FOPS_ARRAY(cs_proc_pressure_sensor_open, cs_proc_event_polling_write),
    FOPS_ARRAY(cs_proc_pressure_sensor_open, cs_proc_event_interrupt_write),
    FOPS_ARRAY(cs_proc_open, cs_proc_switch_key_mode_write),
    FOPS_ARRAY(cs_proc_open, cs_proc_switch_period_write),
    FOPS_ARRAY(cs_proc_open, cs_proc_algorithm_parameter_write),
    FOPS_ARRAY(cs_proc_cpuid_pdid_open, NULL),
    FOPS_ARRAY(cs_proc_chipmodel_open, NULL),
    FOPS_ARRAY(cs_proc_soft_reset_open, NULL),
    FOPS_ARRAY(cs_proc_rst_register_read_open, NULL),
    FOPS_ARRAY(cs_proc_rst_register_clear_open, NULL),
    FOPS_ARRAY(cs_proc_wdt_reset_open, NULL),
    FOPS_ARRAY(cs_proc_open, cs_proc_phone_posture_write),
    FOPS_ARRAY(cs_proc_dac_scan_open, NULL),
    FOPS_ARRAY(cs_proc_pressure_sensor_open, cs_proc_cal_data_write),
    FOPS_ARRAY(cs_proc_open, cs_proc_dome_write),
    FOPS_ARRAY(cs_proc_dome_read_open, NULL),   
    FOPS_ARRAY(cs_proc_open, cs_proc_machine_temperature_write),
    FOPS_ARRAY(cs_proc_open, cs_proc_debug_int_mode_write),
    FOPS_ARRAY(cs_proc_open, cs_proc_adjustable_dataswitch_0x24_write),
    FOPS_ARRAY(cs_proc_ready_status_0x20_open, NULL),  
    FOPS_ARRAY(cs_proc_open, cs_proc_machine_type_write),   
    FOPS_ARRAY(cs_proc_speed_cycle_count_open, NULL), 
    FOPS_ARRAY(cs_proc_calibration_factor_default_open, NULL),
    FOPS_ARRAY(cs_proc_open, cs_proc_calibration_factor_write),
    FOPS_ARRAY(cs_proc_read_calibration_factor_open, NULL),
    FOPS_ARRAY(cs_proc_open, cs_proc_calibration_template_write),
    FOPS_ARRAY(cs_proc_read_calibration_template_open, NULL),
    FOPS_ARRAY(cs_proc_read_calibration_template_default_open, NULL),
    FOPS_ARRAY(cs_proc_pressure_sensor_open, cs_proc_tkadc_data_write),
    FOPS_ARRAY(cs_proc_pressure_sensor_open, cs_proc_tk_rawdata_write),
    FOPS_ARRAY(cs_proc_basecap_data_open, NULL),
    FOPS_ARRAY(cs_proc_cap_detection_open, NULL),
    FOPS_ARRAY(cs_proc_cap_calibration_factor_open, NULL),
    FOPS_ARRAY(cs_proc_cap_edge_calibration_data_open, NULL),
    FOPS_ARRAY(cs_proc_open, cs_proc_cap_calibration_factor_write),
    FOPS_ARRAY(cs_proc_read_cap_calibration_factor_open, NULL),
    FOPS_ARRAY(cs_proc_open, cs_proc_edgecap_calibration_factor_write),
    FOPS_ARRAY(cs_proc_read_edgecap_calibration_factor_open, NULL),
};

/**
 * @brief  cs_sys_create
 * @param
 * @retval
 */
static int cs_procfs_create(void)
{
    int ret = 0;
    int i = 0;
    struct proc_dir_entry *file;

    g_cs_press.p_proc_dir = proc_mkdir(CS_PRESS_NAME, NULL);
    if (g_cs_press.p_proc_dir == NULL) {
        ret = -1;
        goto exit;
    }
    for (i = 0; i < PROC_FOPS_NUM; i++) {
        file = proc_create_data(proc_list[i], 0644, g_cs_press.p_proc_dir, &proc_fops[i], NULL);
        /* file = proc_create(proc_list[i],0644,NULL,&proc_fops[i]); */
        if (file == NULL) {
            ret = -1;
            LOG_ERR("proc %s create failed", proc_list[i]);
            goto err_flag;
        }
    }
    return 0;
err_flag:
    remove_proc_entry(CS_PRESS_NAME, NULL);
exit:
    return ret;
}

static void cs_procfs_delete(void)
{
    int i = 0;

    for (i = 0; i < PROC_FOPS_NUM; i++) {
        remove_proc_entry(proc_list[i], g_cs_press.p_proc_dir);
        LOG_DEBUG("proc %s is removed", proc_list[i]);
    }
    remove_proc_entry(CS_PRESS_NAME, NULL);
}

/* misc node for ndt */
static int cs_press_open(struct inode *inode, struct file *filp)
{
    LOG_DEBUG("cs_press_open\n");
    if (g_cs_press.client == NULL) {
        return -1;
    }
    return 0;
}

static ssize_t cs_press_write(struct file *file, const char __user *buf,
                                    size_t count, loff_t *offset)
{
    int err;
    char *kbuf = NULL;
    char reg;

    kbuf = kzalloc(count, GFP_KERNEL);
    if (!kbuf) {
        err = -ENOMEM;
        goto exit;
    }

    if (copy_from_user(&reg, buf, 1) || copy_from_user(kbuf, buf+1, count)) {
        err = -EFAULT;
        goto exit_kfree;
    }
    err = cs_press_iic_write(reg, kbuf, count);
    if (err >= 0) {
        err = 1;
    }

    exit_kfree:
    kfree(kbuf);
    exit:
    return err;
}

static ssize_t cs_press_read(struct file *filp, char __user *buf, size_t count, loff_t *off)
{
    int err = 0;
    char *kbuf = NULL;
    char reg = 0;

    kbuf = kzalloc(count, GFP_KERNEL);
    if (!kbuf) {
        err = -ENOMEM;
        goto exit;
    }
    /* get reg addr buf[0] */
    if (copy_from_user(&reg, buf, 1)) {
        err = -EFAULT;
        goto exit_kfree;
    }
    err = cs_press_iic_read(reg, kbuf, count);
    if (err < 0)
        goto exit_kfree;
    if (copy_to_user(buf+1, kbuf, count)) {
        err = -EFAULT;
    } else {
        err = 1;
    }
    exit_kfree:
    kfree(kbuf);
    exit:
    return err;
}

static int cs_press_release(struct inode *inode, struct file *filp)
{
    return 0;
}
/*
 * @ misc device file operation
 */
static const struct file_operations cs_press_fops = {
    .owner = THIS_MODULE,
    .open = cs_press_open,
    .write = cs_press_write,
    .read = cs_press_read,
    .release = cs_press_release,
};

static struct miscdevice cs_press_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = MISC_DEVICE_NAME,
    .fops  = &cs_press_fops,
};

#if 1
static int cs_press_event_open(struct inode *inode, struct file *file)
{
    if (!g_cs_press_event_dev.is_initialized) {
        return -EINVAL;
    }
    return 0;
}

static ssize_t cs_press_event_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
    struct cs_press_event_data event;
    struct cs_press_event_data *event_data;
    if (!g_cs_press_event_dev.is_initialized || count < sizeof(event)) {
        return -EINVAL;
    }
    spin_lock(&g_cs_press_event_dev.event_lock);
    if (g_cs_press_event_dev.event_count == 0) {
        spin_unlock(&g_cs_press_event_dev.event_lock);
        return -EAGAIN;
    }
    event_data = list_first_entry(&g_cs_press_event_dev.event_list, struct cs_press_event_data, list);
    if (!event_data) {
        spin_unlock(&g_cs_press_event_dev.event_lock);
        return -EAGAIN;
    }
    list_del(&event_data->list);
    g_cs_press_event_dev.event_count--;
    spin_unlock(&g_cs_press_event_dev.event_lock);

    event.timestamp = event_data->timestamp;
    event.action = event_data->action;
    event.level = event_data->level;
    event.area = event_data->area;

    kfree(event_data);
    if (copy_to_user(buf, &event, sizeof(event))) {
        return -EFAULT;
    }
    return sizeof(event);
}

static int cs_press_event_release(struct inode *inode, struct file *file)
{
    return 0;
}

static unsigned int cs_press_event_poll(struct file *file, poll_table *wait)
{
    unsigned int ret = 0;
    if (!g_cs_press_event_dev.is_initialized) {
        return ret;
    }
    poll_wait(file, &g_cs_press_event_dev.wait, wait);
    spin_lock(&g_cs_press_event_dev.event_lock);
    if (g_cs_press_event_dev.event_count > 0) {
        ret = POLLIN | POLLRDNORM;
    }
    spin_unlock(&g_cs_press_event_dev.event_lock);

    return ret;
}

static const struct file_operations cs_press_event_fops = {
    .owner = THIS_MODULE,
    .open = cs_press_event_open,
    .read = cs_press_event_read,
    .release = cs_press_event_release,
    .poll = cs_press_event_poll,
};

static struct miscdevice cs_press_event_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = MISC_EVENT_DEVICE_NAME,
    .fops  = &cs_press_event_fops,
};

static void cs_press_event_updata(struct cs_press_event_data *data)
{
    struct cs_press_event_data *old_event_data = NULL;
    struct cs_press_event_data *event_data = NULL;
    if (!g_cs_press_event_dev.is_initialized) {
        return;
    }

    event_data = kmalloc(sizeof(struct cs_press_event_data), GFP_KERNEL);
    if (!event_data) {
        LOG_ERR("failed to allocate event data\n");
        return;
    }
    memcpy(event_data, data, sizeof(struct cs_press_event_data));
    spin_lock(&g_cs_press_event_dev.event_lock);
    if (g_cs_press_event_dev.event_count >= EVENT_BUFFER_COUNT) {
        old_event_data = list_first_entry(&g_cs_press_event_dev.event_list, struct cs_press_event_data, list);
        list_del(&old_event_data->list);
        g_cs_press_event_dev.event_count--;
        kfree(old_event_data);
    }
    g_cs_press_event_dev.event_count++;
    list_add_tail(&event_data->list, &g_cs_press_event_dev.event_list);
    spin_unlock(&g_cs_press_event_dev.event_lock);
    wake_up_interruptible(&g_cs_press_event_dev.wait);
}

static void cs_press_event_init(void)
{
    if (g_cs_press_event_dev.is_initialized) {
        return;
    }
    LOG_DEBUG("cs_press_event_init\n");
    init_waitqueue_head(&g_cs_press_event_dev.wait);
    INIT_LIST_HEAD(&g_cs_press_event_dev.event_list);
    g_cs_press_event_dev.event_count = 0;
    spin_lock_init(&g_cs_press_event_dev.event_lock);
    misc_register(&cs_press_event_misc);
    g_cs_press_event_dev.is_initialized = true;
    return;
}

static void cs_press_event_exit(void)
{
    struct cs_press_event_data *event_data = NULL;
    struct cs_press_event_data *tmp = NULL;
    if (!g_cs_press_event_dev.is_initialized) {
        return;
    }
    LOG_DEBUG("cs_press_event_exit\n");
    g_cs_press_event_dev.is_initialized = false;
    misc_deregister(&cs_press_event_misc);
    spin_lock(&g_cs_press_event_dev.event_lock);
    list_for_each_entry_safe(event_data, tmp, &g_cs_press_event_dev.event_list, list) {
        list_del(&event_data->list);
        kfree(event_data);
        g_cs_press_event_dev.event_count--;
    }
    g_cs_press_event_dev.event_count = 0;
    spin_unlock(&g_cs_press_event_dev.event_lock);
    return;
}
#endif

static int cs_press_probe(struct i2c_client *client)
{
    int ret = -1;

    LOG_DEBUG("probe init\n");
    ret = misc_register(&cs_press_misc); /* dev node */

    cs_press_event_init();

    g_cs_press.client = client;
    cs_parse_dts(g_cs_press.client);
    cs_press_struct_init();
    cs_procfs_create();                 /* proc node */
#ifdef INT_SET_EN
    eint_init();
#endif

    INIT_DELAYED_WORK(&g_cs_press.update_worker, update_work_func);
    schedule_delayed_work(&g_cs_press.update_worker, msecs_to_jiffies(2000));
    LOG_ERR("update_work_func start,delay 2s.\n");

/*
 * #ifdef I2C_CHECK_SCHEDULE
 *     INIT_DELAYED_WORK(&g_cs_press.i2c_check_worker, i2c_check_func);
 *     schedule_delayed_work(&g_cs_press.i2c_check_worker, msecs_to_jiffies(CHECK_DELAY_TIME));
 *     LOG_ERR("i2c_check_func start,delay 20s.\n");
 * #endif
 */
    LOG_ERR("end!\n");
    return 0;
}

static void cs_press_remove(struct i2c_client *client)
{
    /* delete device */
    if (g_cs_press.client == NULL) {
        return;
    }
    LOG_DEBUG("cs_remove\n");
    cs_unregister_dts();
    cs_procfs_delete();
#ifdef INT_SET_EN
    eint_exit();
#endif

    cs_press_event_exit();

    misc_deregister(&cs_press_misc);
    g_cs_press.client = NULL;
}

/*
 * @traditional match list,use thie when not using dts
 */
static const struct i2c_device_id cs_press_id[] = {
    {CS_PRESS_NAME, 0},
    {}
};

/*
 * @dts match list
 */
static const struct of_device_id cs_press_match[] = {
    { .compatible = "chipsea,cs_press" },
    {}
};

/**
 * @Support fast loading of hot swap devices
 */
MODULE_DEVICE_TABLE(i2c, cs_press_id);

/* i2c driver struct */
static struct i2c_driver cs_press_driver = {
    .probe = cs_press_probe,
    .remove = cs_press_remove,
    .driver = {
            .owner = THIS_MODULE,
            .name = CS_PRESS_NAME,
            .of_match_table = of_match_ptr(cs_press_match),
           },
    .id_table = cs_press_id,
};

static int __init cs_press_init(void)
{
    int ret = 0;

    LOG_DEBUG("module init\n");

    ret = i2c_add_driver(&cs_press_driver);
    return ret;
}

static void __exit cs_press_exit(void)
{
    LOG_DEBUG("module exit\n");
    i2c_del_driver(&cs_press_driver);
    cs_procfs_delete();
}

module_init(cs_press_init);
module_exit(cs_press_exit);
MODULE_LICENSE("GPL");
