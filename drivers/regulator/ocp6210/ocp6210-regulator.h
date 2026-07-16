// SPDX-License-Identifier: GPL-2.0+
/*
 * OCP6210, Multi-Output Regulators
 * Copyright (C) 2026  Motorola Mobility LLC,
 *
 * Author: Chen Zhiming, Motorola Mobility LLC,
 */

#ifndef __OCP6210_REGISTERS_H__
#define __OCP6210_REGISTERS_H__

/* Registers */
#define OCP6210_REG_NUM (OCP6210_SEQ_STATUS-OCP6210_CHIP_REV+1)

#define OCP6210_CHIP_REV 0x00
#define OCP6210_CURRENT_LIMITSEL 0x01
#define OCP6210_DISCHARGE_RESISTORS 0x02
#define OCP6210_LDO1_VOUT 0x03
#define OCP6210_LDO2_VOUT 0x04
#define OCP6210_LDO3_VOUT 0x05
#define OCP6210_LDO4_VOUT 0x06
#define OCP6210_ID_REG    0X07
#define OCP6210_LDO1_LDO2_SEQ 0x0a
#define OCP6210_LDO3_LDO4_SEQ 0x0b
#define OCP6210_LDO_EN 0x0e
#define OCP6210_SEQ_STATUS 0x0f


/* OCP6210_LDO1_VSEL ~ OCP6210_LDO4_VSEL =
 * 0x03, 0x04, 0x05, 0x06
 */
#define  OCP6210_LDO1_VSEL                      OCP6210_LDO1_VOUT
#define  OCP6210_LDO2_VSEL                      OCP6210_LDO2_VOUT
#define  OCP6210_LDO3_VSEL                      OCP6210_LDO3_VOUT
#define  OCP6210_LDO4_VSEL                      OCP6210_LDO4_VOUT


#define  OCP6210_VSEL_SHIFT                     0
#define  OCP6210_VSEL_MASK                      (0xff << 0)

#define  OCP6210_N_VOLTAGES                     256

#define  AWP37014_ID                            0x0A
#define  OCP6210A_ID                             0x00
#define  OCP6210B_ID                             0x01
#define  OCP6210_ID2                            0x03

#endif /* __OCP6210_REGISTERS_H__ */
