/**
 * @file    acdc_driver_nxr.h
 * @brief   ACDC永联协议驱动(移植自jxps-deep-osc)
 */
#ifndef __ACDC_DRIVER_NXR_H
#define __ACDC_DRIVER_NXR_H

#include "acdc_common.h"

#define MCU_ADDR_NXR                0xF0    // 默认监控地址
#define ACDC_ADDR_DEFAULT_NXR       0x00    // 默认模块地址

uint8_t acdc_init_nxr(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func);

#endif // __ACDC_DRIVER_NXR_H
