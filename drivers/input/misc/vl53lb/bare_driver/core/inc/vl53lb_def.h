/******************************************************************************
 * This file is part of VL53LB Core Driver
 *
 * Copyright (C) 2026, STMicroelectronics
 * All Rights Reserved
 *
 *****************************************************************************/

#ifndef VL53LB_DEF_H_
#define VL53LB_DEF_H_

#ifdef __cplusplus
extern "C" {
#endif

#define READ_BUFFER_SIZE       848U
#define IR_BUFFER_MAX_SIZE     400U
#define CONFIG_BUFFER_MAX_SIZE 193U
#define PATCH_MAX_SIZE         1024U

/** use where fractional values are expected
 *
 * Given a floating point value f it's .16 bit point is (int)(f*(1<<16))*/
typedef uint32_t vl53lb_fix_point_16_16_t;

#define VL53LB_FIXPOINT1616TOFIXPOINT44(Value) (uint16_t)((Value >> 12) & 0xFFFF)
#define VL53LB_FIXPOINT44TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 12)

#define VL53LB_FIXPOINT1616TOFIXPOINT72(Value) (uint16_t)((Value >> 14) & 0xFFFF)
#define VL53LB_FIXPOINT72TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 14)

#define VL53LB_FIXPOINT1616TOFIXPOINT97(Value) (uint16_t)((Value >> 9) & 0xFFFF)
#define VL53LB_FIXPOINT97TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 9)

#define VL53LB_FIXPOINT1616TOFIXPOINT88(Value) (uint16_t)((Value >> 8) & 0xFFFF)
#define VL53LB_FIXPOINT88TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 8)

#define VL53LB_FIXPOINT1616TOFIXPOINT412(Value) (uint16_t)((Value >> 4) & 0xFFFF)
#define VL53LB_FIXPOINT412TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 4)

#define VL53LB_FIXPOINT1616TOFIXPOINT313(Value) (uint16_t)((Value >> 3) & 0xFFFF)
#define VL53LB_FIXPOINT313TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 3)

#define VL53LB_FIXPOINT1616TOFIXPOINT08(Value) (uint8_t)((Value >> 8) & 0x00FF)
#define VL53LB_FIXPOINT08TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 8)

#define VL53LB_FIXPOINT1616TOFIXPOINT53(Value) (uint8_t)((Value >> 13) & 0x00FF)
#define VL53LB_FIXPOINT53TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 13)

#define VL53LB_FIXPOINT1616TOFIXPOINT102(Value) (uint16_t)((Value >> 14) & 0x0FFF)
#define VL53LB_FIXPOINT102TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 14)

#define VL53LB_FIXPOINT1616TOFIXPOINT142(Value) (uint16_t)((Value >> 14) & 0xFFFF)
#define VL53LB_FIXPOINT142TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 14)

#define VL53LB_FIXPOINT1616TOFIXPOINT160(Value) (uint16_t)((Value >> 16) & 0xFFFF)
#define VL53LB_FIXPOINT160TOFIXPOINT1616(Value) (vl53lb_fix_point_16_16_t)((uint32_t)Value << 16)

#define VL53LB_MAKEUINT16(lsb, msb) (uint16_t)((((uint16_t)msb) << 8) + (uint16_t)lsb)

typedef struct {
    uint8_t die_data[8];
    uint8_t die_data_read;
    uint8_t is_running;
    uint8_t ranging_mode;
    uint8_t ranging_it; /* configuration status: 1 fires IT at each ranging else value is 0 */
    uint8_t start_stop_gpio_not_reg;
    uint32_t integration_time_us;
    uint16_t ranging_frequency_hz; /* 8.8 format 0.1 to 60.0 Hz */
    uint8_t tdither_max;
    uint8_t result_packet_enables;
    uint8_t hist_copy_en;
    uint8_t hist_pipe_rate_fractional_bits;
    uint16_t lowest_address;  /* lowest address read in GO1 results address space */
    uint16_t highest_address; /* highest address read in GO1 results address space */
} vl53lb_devcfg_t;

/**
 * @brief Internal data for core driver
 */

typedef struct {
    vl53lb_devcfg_t cfg;
    union {
        uint8_t read_buffer[READ_BUFFER_SIZE];
        uint32_t ir_buffer[IR_BUFFER_MAX_SIZE];
    } u;
} vl53lb_devdata_t;

#ifdef __cplusplus
}
#endif

#endif /* VL53LB_DEF_H_ */
