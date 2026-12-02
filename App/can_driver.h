/**
 * @file    can_driver.h
 * @brief   CAN驱动封装层(仿jxps-deep-osc的can_driver分层, bxCAN实现)
 *          驱动层不认识应用层: 接收经弱函数can_receive_process分发给应用层重定义
 */
#ifndef __CAN_DRIVER_H
#define __CAN_DRIVER_H

#include "stm32f1xx_hal.h"

/* 接收/发送计数器(只增, 供can_stat_1s_tick按秒差值转存) */
extern volatile uint32_t can_rx_frame_cnt;  /* 实际取走并分发的帧数 */
extern volatile uint32_t can_tx_queue_cnt;  /* 发送成功入队次数 */
extern volatile uint32_t can_tx_drop_cnt;   /* 发送被丢弃次数 */

/* 每秒通信统计(移植自jxps-hipims-basic的CAN_send_fail_freq每秒转存机制) */
typedef struct {
    uint32_t tx_freq;       /* 本秒成功入队帧数 */
    uint32_t tx_fail_freq;  /* 本秒发送失败次数(邮箱满/入队错误, 对应参考工程pSendFail) */
    uint32_t rx_freq;       /* 本秒接收帧数(中断取走并分发) */
} can_stat_t;

/**
 * @brief 每秒调用一次: 按计数器差值转存本秒通信统计
 * @param out 输出统计(可为0, 仅刷新窗口)
 */
void can_stat_1s_tick(can_stat_t* out);

/* bus-off状态与恢复 */
extern volatile uint32_t can_bus_off_cnt;   /* bus-off发生(检测到并处理)总次数 */

/**
 * @brief 检查bus-off并软件复位恢复(can_bus_off_check_reset)
 *        ABOM虽使能, 硬件自动恢复需等129*11隐性位总线空闲;
 *        本函数Stop->Start立即重入初始化模式: 快速恢复+清错误计数+重开接收中断
 * @param hcan 句柄
 * @return 1=检测到bus-off并已复位恢复, 0=总线正常
 */
uint8_t can_bus_off_check_reset(CAN_HandleTypeDef* hcan);

/**
 * @brief 配置过滤器并启动CAN(过滤参数为29位逻辑ID值, 内部换算寄存器布局)
 * @param hcan      句柄
 * @param filter    逻辑过滤ID(如 目标地址<<8)
 * @param mask      逻辑过滤掩码(如 0xFF<<8)
 * @param it_enable 1=使能FIFO0接收中断
 */
void can_init(CAN_HandleTypeDef* hcan, uint32_t filter, uint32_t mask, uint8_t it_enable);

/**
 * @brief 扩展帧发送(邮箱满时直接返回失败, 不阻塞)
 * @param header 29位扩展ID
 * @param data   数据(最多8字节)
 * @param length 数据长度
 * @return HAL_OK=成功
 */
HAL_StatusTypeDef can_send_to_fifo(CAN_HandleTypeDef* hcan, uint32_t header, uint8_t* data, uint32_t length);

/**
 * @brief 取走FIFO0中全部报文并逐帧分发(接收中断/轮询共用)
 */
void can_handle_rx_frame(CAN_HandleTypeDef* hcan);

/**
 * @brief 接收分发(弱函数): 应用层重定义, 参数与osc一致
 */
__weak void can_receive_process(CAN_HandleTypeDef* hcan, uint32_t header, uint8_t* data, uint16_t length);

#endif /* __CAN_DRIVER_H */
