/**
 * @file    acdc_driver_th.h
 * @brief   ACDC通合协议驱动(移植自jxps-deep-osc)
 */
#ifndef __ACDC_DRIVER_TH_H
#define __ACDC_DRIVER_TH_H

#include "acdc_common.h"

#define MCU_ADDR_TH             0xA0
#define ACDC_ADDR_DEFAULT_TH    0x01

uint8_t acdc_init_th(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func);

#endif // __ACDC_DRIVER_TH_H
