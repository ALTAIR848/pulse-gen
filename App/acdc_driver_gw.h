/**
 * @file    acdc_driver_gw.h
 * @brief   ACDC国网协议驱动(移植自jxps-deep-osc)
 *          基于 QGDW 10233.13—2021 标准
 *          在协议表述中的设备,功率控制模块即为单片机，充电模块即为ACDC
 *
 *  通讯协议: 缺省 125Kbps, CAN2.0B 扩展帧(29位标识符), 数据项低字节先发
 *
 *  数据构成: 标识符(29位) + 数据域(8字节)
 *  标识符分4个部分:
 *  位数    28-26      23-16      15-8         7-0
 *  定位  优先权(3位) PDU格式(8位) 目的地址(8位)  源地址(8位)
 *
 *  通讯地址: 以电源模块为主，它的地址就是目的地址，源地址就是单片机的CAN总线地址
 *  功率控制模块    |   地址范围：0xA0 ～ 0xAE,0xAF 作为广播地址使用
 *  充电模块       |   地址范围：0x20 ～ 0x9E,0x9F 作为广播地址使用
 */
#ifndef __ACDC_DRIVER_GW_H
#define __ACDC_DRIVER_GW_H

#include "acdc_common.h"

#define ACDC_PROTOCOL_GW        0       // 国网

#define MCU_ADDR_DEFAULT_GW     0xA0    // 单片机默认地址
#define ACDC_ADDR_DEFAULT_GW    0x80    // ACDC默认地址

#define MCU_ADDR_ALL_GW         0xAF    // 单片机广播地址
#define ACDC_ADDR_ALL_GW        0x9F    // ACDC国网广播地址

uint8_t acdc_init_gw(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func);

#endif // __ACDC_DRIVER_GW_H
