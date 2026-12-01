/**
 * @file    acdc_driver_infy.h
 * @brief   ACDC英飞源协议驱动(移植自jxps-deep-osc)
 *
 *  缺省 125Kbps, CAN2.0B 扩展帧(29位标识符), 数据项高字节先发(定点+浮点)
 *
 *  标识符分5个部分:
 *  位数    26-28       22-25     16-21      8-15         0-7
 *  定位  错误码(3位)  设备号(4位) 命令号(6位) 目的地址(8位)  源地址(8位)
 *  设备号: 0xA-监控与单个整流模块之间协议, 0xB-监控与整组整流模块之间协议
 *  源地址范围 0xF0-0xF8(最多9个单片机), 默认0xF0
 *  目的地址范围 0x00-0x3B(最多60个模块并联), 0x3F是广播地址
 */
#ifndef __ACDC_DRIVER_INFY_H
#define __ACDC_DRIVER_INFY_H

#include "acdc_common.h"

#define MCU_ADDR_INFY                  0xF0
#define ACDC_ADDR_DEFAULT_INFY         0x00      //默认地址

uint8_t acdc_init_infy(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func);

#endif // __ACDC_DRIVER_INFY_H
