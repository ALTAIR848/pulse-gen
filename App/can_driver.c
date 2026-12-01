/**
 * @file    can_driver.c
 * @brief   CAN驱动封装层bxCAN实现
 *          硬件用法参照jxps-hipims-basic(F103/F4同外设), 分层封装仿jxps-deep-osc
 *
 *  与osc(FDCAN)的差异点:
 *  - TxHeader: FDCAN结构 -> CAN_TxHeaderTypeDef(IDE/RTR/DLC), 发送用
 *    GetTxMailboxesFreeLevel + AddTxMessage(3邮箱, 满则拒绝不阻塞)
 *  - 过滤器: bxCAN 32位掩码寄存器布局 = ID29<<3 | IDE(bit2), lib层内部换算,
 *    调用点仍像osc一样传"29位逻辑ID值"(与basic的<<11公式等价)
 *  - Bus-off: bxCAN靠ABOM(已使能)自动恢复, 无需osc的手动清CCCR流程
 *  - 接收中断: FDCAN回调 -> USB_LP_CAN1_RX0_IRQHandler(见stm32f1xx_it.c)
 */
#include "can_driver.h"

void can_init(CAN_HandleTypeDef* hcan, uint32_t filter, uint32_t mask, uint8_t it_enable) {
    CAN_FilterTypeDef config = {0};
    uint32_t id_reg = (filter << 3) | 0x4u;     /* 29位ID<<3 + IDE=1(只匹配扩展帧) */
    uint32_t mask_reg = (mask << 3) | 0x4u;

    config.FilterBank = 0;
    config.FilterMode = CAN_FILTERMODE_IDMASK;
    config.FilterScale = CAN_FILTERSCALE_32BIT;
    config.FilterIdHigh = (uint16_t)(id_reg >> 16);
    config.FilterIdLow = (uint16_t)id_reg;
    config.FilterMaskIdHigh = (uint16_t)(mask_reg >> 16);
    config.FilterMaskIdLow = (uint16_t)mask_reg;
    config.FilterFIFOAssignment = CAN_RX_FIFO0;
    config.FilterActivation = ENABLE;
    config.SlaveStartFilterBank = 14;

    (void)HAL_CAN_ConfigFilter(hcan, &config);
    (void)HAL_CAN_Start(hcan);

    if (it_enable == 1u) {
        (void)HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
}

HAL_StatusTypeDef can_send_to_fifo(CAN_HandleTypeDef* hcan, uint32_t header, uint8_t* data, uint32_t length) {
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t mailbox;

    if ((length == 0u) || (length > 8u)) {
        return HAL_ERROR;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0u) {
        return HAL_ERROR;       /* 3个邮箱全忙: 丢弃(自动重传已开, 忙说明总线阻塞) */
    }

    tx_header.IDE = CAN_ID_EXT;
    tx_header.ExtId = header;   /* 29位逻辑ID(优先级|PF|目的|源) */
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = length;
    tx_header.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(hcan, &tx_header, data, &mailbox);
}

void can_handle_rx_frame(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    /* 取空FIFO0, 防止中断退出后立即重复进入(while而非if) */
    while (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) == HAL_OK) {
        can_receive_process(hcan, header.ExtId, data, (uint16_t)header.DLC);
    }
}

/* 弱定义兜底: 应用层未重定义时静默丢弃, 保证可独立编译 */
__weak void can_receive_process(CAN_HandleTypeDef* hcan, uint32_t header, uint8_t* data, uint16_t length) {
    (void)hcan;
    (void)header;
    (void)data;
    (void)length;
}
