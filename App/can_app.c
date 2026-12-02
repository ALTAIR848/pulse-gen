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

/* 错误处理状态(前置声明: can_app_acdc_on中会复位) */
static uint32_t s_last_rx_cnt = 0u;    /* 上秒模块帧计数快照 */
static uint8_t  s_rx_idle_s = 0u;      /* 连续无模块帧秒数 */
static uint8_t  s_online_seen = 0u;    /* 曾收到过本模块帧 */

/* 本机CAN发送函数: 注册给ACDC实例, 协议层经函数指针调用 */
static uint8_t can1_send_data(uint32_t header, uint8_t* data, uint32_t length) {
    return (can_send_to_fifo(&hcan, header, data, length) == HAL_OK) ? (uint8_t)SUCCESS : (uint8_t)FAIL;
}

void can_app_init(void) {
    /* 启动CAN: 只收目的地址=本机0xA0的扩展帧, 源地址在gw协议层按实例分发 */
    can_init(&hcan, (uint32_t)MCU_ADDR_DEFAULT_GW << 8, 0xFFu << 8, 1u);

    /* 初始化gw电源0x80: 注册发送函数, 并下发一次关机帧确保模块初始为停机态 */
    acdc_init_gw(&acdc1, ACDC_ADDR_DEFAULT_GW, can1_send_data);
}

void can_app_1s_task(void) {
    (void)acdc_heartbeat(&acdc1);
}

/* 功率给定换算: KW定点(x100) -> 满量程比例(20.00KW=1.0) */
static float pwr_ratio(uint16_t pwr_x100) {
    float kw = (float)pwr_x100 / 100.0f;
    float ratio = kw / 20.0f;

    return (ratio > 1.0f) ? 1.0f : ratio;
}

void can_app_acdc_apply_set(uint16_t vol_x10, uint16_t cur_x100, uint16_t pwr_x100) {
    (void)acdc_set_vol_cur(&acdc1,
                           (float)vol_x10 / 10.0f,
                           (float)cur_x100 / 100.0f,
                           pwr_ratio(pwr_x100));
}

void can_app_acdc_on(uint16_t vol_x10, uint16_t cur_x100, uint16_t pwr_x100) {
    /* 开机尝试前清除模块错误锁存: 模块故障排除后允许重试,
     * 若故障仍在, 下次遥测会重新置位并再次触发自动关机 */
    acdc1.status.error_status_sum = 0u;
    s_rx_idle_s = 0u;

    /* 先下发电压电流/功率给定, 再开机 */
    can_app_acdc_apply_set(vol_x10, cur_x100, pwr_x100);
    (void)acdc_turn_on_off(&acdc1, 1u);
}

void can_app_acdc_off(void) {
    (void)acdc_turn_on_off(&acdc1, 0u);
}

void can_app_acdc_readback(uint16_t *vol_x10, uint16_t *cur_x100, uint16_t *kw_x100) {
    if (vol_x10 != 0) {
        float v = acdc1.status.vol_out;

        *vol_x10 = (v <= 0.0f) ? 0u : (uint16_t)(v * 10.0f);
    }

    if (cur_x100 != 0) {
        float c = acdc1.status.cur_out;

        *cur_x100 = (c <= 0.0f) ? 0u : (uint16_t)(c * 100.0f);
    }

    if (kw_x100 != 0) {
        float p = acdc1.status.power_out;

        *kw_x100 = (p <= 0.0f) ? 0u : (uint16_t)(p * 100.0f);
    }
}

/* 重定义lib层弱函数: 接收分发(后续多协议/多实例在此扩展) */
void can_receive_process(CAN_HandleTypeDef* hcan, uint32_t header, uint8_t* data, uint16_t length) {
    (void)hcan;
    acdc1.func.receive_data(&acdc1, header, data, length);
}

/* ---- CAN通信错误处理(移植自jxps-hipims-basic) ---- */
uint8_t can_app_error_1s_tick(const can_stat_t* st) {
    uint8_t err = CAN_APP_ERR_NONE;

    /* 1. 发送失败频率检查(CAN_Connect_Check等价) */
    if ((st != 0) && (st->tx_fail_freq > CAN_APP_TX_FAIL_LIMIT)) {
        err |= CAN_APP_ERR_TX_FAIL;
    }

    /* 2. 模块帧接收超时检查(ACDC_Init_Check的运行时等价:
     *    参考工程开机查ID回读, 此处查遥测/心跳帧是否持续到达) */
    if (acdc1.comm.rx_counter != s_last_rx_cnt) {
        s_last_rx_cnt = acdc1.comm.rx_counter;
        s_rx_idle_s = 0u;
        s_online_seen = 1u;
    } else if (s_online_seen != 0u) {
        s_rx_idle_s++;
    }

    if (s_rx_idle_s >= CAN_APP_RX_TIMEOUT_S) {
        err |= CAN_APP_ERR_ACDC_TIMEOUT;
    }
    return err;
}

uint32_t can_app_acdc_module_errors(void) {
    return acdc1.status.error_status_sum;
}

uint8_t can_app_acdc_online(void) {
    return (uint8_t)((s_online_seen != 0u) && (s_rx_idle_s < CAN_APP_RX_TIMEOUT_S));
}
