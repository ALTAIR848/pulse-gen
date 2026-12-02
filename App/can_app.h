/**
 * @file    can_app.h
 * @brief   CAN应用层: ACDC电源实例管理(仿jxps-deep-osc的acdc_can分层)
 */
#ifndef __CAN_APP_H
#define __CAN_APP_H

#include <stdint.h>
#include "can_driver.h"
#include "acdc_common.h"

extern ACDC acdc1;      /* gw电源实例(地址0x80), 后续UI/控制逻辑直接操作此实例 */

void can_app_init(void);        /* 启动CAN+过滤, 初始化acdc1 */
void can_app_1s_task(void);     /* 主循环1秒调度: 发送acdc1心跳 */

/* ACDC控制封装(定点入参: V x10, A x100, KW x100) */
void can_app_acdc_apply_set(uint16_t vol_x10, uint16_t cur_x100, uint16_t pwr_x100);
void can_app_acdc_on(uint16_t vol_x10, uint16_t cur_x100, uint16_t pwr_x100);
void can_app_acdc_off(void);
void can_app_acdc_readback(uint16_t *vol_x10, uint16_t *cur_x100, uint16_t *kw_x100);

/* ---- CAN通信错误处理(移植自jxps-hipims-basic) ----
 * 参考工程机制: CNA_Send_CMD失败计数 -> 1s转存CAN_send_fail_freq ->
 * CAN_Connect_Check超阈值判故障; ACDC状态错误位 -> 运行中自动关机 */
#define CAN_APP_ERR_NONE            0x00u
#define CAN_APP_ERR_TX_FAIL         0x01u  /* 单秒发送失败次数超阈值 */
#define CAN_APP_ERR_ACDC_TIMEOUT    0x02u  /* ACDC曾在线但连续N秒无模块帧 */

#define CAN_APP_TX_FAIL_LIMIT       5u     /* 单秒发送失败阈值(参考max_can_fail_freq) */
#define CAN_APP_RX_TIMEOUT_S        3u     /* 连续无模块帧秒数判离线 */

uint8_t can_app_error_1s_tick(const can_stat_t* st);  /* 每秒调用, 返回错误位 */
uint32_t can_app_acdc_module_errors(void);  /* ACDC模块错误位汇总(error_status_sum) */
uint8_t can_app_acdc_online(void);          /* 模块是否在线(近期收到过本模块帧) */

#endif /* __CAN_APP_H */
