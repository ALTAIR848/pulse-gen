/**
 * @file    can_app.c
 * @brief   CAN应用层实现(仿jxps-deep-osc的acdc_can.c分层结构)
 *          重定义lib层弱函数can_receive_process, 分发给ACDC实例
 */
#include "can_app.h"
#include "can.h"
#include "acdc_driver.h"
#include "acdc_driver_gw.h"
#include "utils.h"

ACDC acdc1;     /* gw电源实例, 地址0x80(ACDC_ADDR_DEFAULT_GW) */

/* 本机CAN发送函数: 注册给ACDC实例, 协议层经函数指针调用 */
static uint8_t can1_send_data(uint32_t header, uint8_t* data, uint32_t length) {
    return (can_send_to_fifo(&hcan, header, data, length) == HAL_OK) ? (uint8_t)SUCCESS : (uint8_t)FAIL;
}

void can_app_init(void) {
    /* 先启动CAN(过滤器: 只收目的地址=本机0xA0的扩展帧, 源地址在应用层按实例分发) */
    can_init(&hcan, (uint32_t)MCU_ADDR_DEFAULT_GW << 8, 0xFFu << 8, 1u);

    /* 初始化gw电源0x80: 注册发送函数, 并下发一次关机帧确保模块初始为停机态 */
    acdc_init_gw(&acdc1, ACDC_ADDR_DEFAULT_GW, can1_send_data);
}

void can_app_1s_task(void) {
    (void)acdc_heartbeat(&acdc1);
}

/* 重定义lib层弱函数: 接收分发(后续多协议/多实例在此扩展) */
void can_receive_process(CAN_HandleTypeDef* hcan, uint32_t header, uint8_t* data, uint16_t length) {
    (void)hcan;
    acdc1.func.receive_data(&acdc1, header, data, length);
}
