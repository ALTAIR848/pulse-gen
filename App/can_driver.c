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

#define CAN_MODE_WAIT_TIMEOUT   100000u

volatile uint32_t can_rx_frame_cnt = 0u;    /* 实际取走并分发的帧数 */
volatile uint32_t can_tx_queue_cnt = 0u;    /* AddTxMessage成功入队次数 */
volatile uint32_t can_tx_drop_cnt = 0u;     /* 邮箱忙被丢弃次数 */
volatile uint32_t can_bus_off_cnt = 0u;     /* bus-off发生总次数 */

/**
 * @brief 请求进入bxCAN初始化模式并等待确认
 */
static void can_enter_init_mode(CAN_HandleTypeDef* hcan) {
    volatile uint32_t timeout;

    hcan->Instance->MCR |= CAN_MCR_INRQ;              /* 请求进入初始化模式 */
    timeout = CAN_MODE_WAIT_TIMEOUT;
    while (((hcan->Instance->MSR & CAN_MSR_INAK) == 0u) && (timeout > 0u)) {
        timeout--;
    }
}

/**
 * @brief 退出bxCAN初始化模式并等待确认(回到正常模式)
 */
static void can_exit_init_mode(CAN_HandleTypeDef* hcan) {
    volatile uint32_t timeout;

    hcan->Instance->MCR &= ~CAN_MCR_INRQ;             /* 退出初始化模式 */
    timeout = CAN_MODE_WAIT_TIMEOUT;
    while (((hcan->Instance->MSR & CAN_MSR_INAK) != 0u) && (timeout > 0u)) {
        timeout--;
    }
}

void can_init(CAN_HandleTypeDef* hcan, uint32_t filter, uint32_t mask, uint8_t it_enable) {
    CAN_FilterTypeDef config = {0};
    uint32_t id_reg = (filter << 3) | 0x4u;     /* 29位ID<<3 + IDE=1(只匹配扩展帧) */
    uint32_t mask_reg = (mask == 0u) ? 0u : ((mask << 3) | 0x4u);  /* mask=0: 全部位不比对=接收所有帧 */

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

    /* 关键: F1的过滤器寄存器(含FFA1R激活位)必须在初始化模式下写。
     * HAL_CAN_Init结束时会退出初始化模式, 故这里先手动进初始化模式,
     * 配置过滤器后再退出, 最后Start。
     * 之前顺序(先ConfigFilter后切模式)导致FFA1R=0、过滤器未激活 -> 只发不收。 */
    can_enter_init_mode(hcan);
    (void)HAL_CAN_ConfigFilter(hcan, &config);
    can_exit_init_mode(hcan);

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
        can_tx_drop_cnt++;
        return HAL_ERROR;       /* 3个邮箱全忙: 丢弃(自动重传已开, 忙说明总线阻塞) */
    }

    tx_header.IDE = CAN_ID_EXT;
    tx_header.ExtId = header;   /* 29位逻辑ID(优先级|PF|目的|源) */
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = length;
    tx_header.TransmitGlobalTime = DISABLE;

    HAL_StatusTypeDef st = HAL_CAN_AddTxMessage(hcan, &tx_header, data, &mailbox);
    if (st == HAL_OK) {
        can_tx_queue_cnt++;
    } else {
        can_tx_drop_cnt++;
    }
    return st;
}

void can_stat_1s_tick(can_stat_t* out) {
    static uint32_t last_tx = 0u;
    static uint32_t last_drop = 0u;
    static uint32_t last_rx = 0u;

    uint32_t tx = can_tx_queue_cnt;
    uint32_t drop = can_tx_drop_cnt;
    uint32_t rx = can_rx_frame_cnt;

    if (out != 0) {
        out->tx_freq = tx - last_tx;
        out->tx_fail_freq = drop - last_drop;
        out->rx_freq = rx - last_rx;
    }
    last_tx = tx;
    last_drop = drop;
    last_rx = rx;
}

uint8_t can_bus_off_check_reset(CAN_HandleTypeDef* hcan) {
    if ((hcan->Instance->ESR & CAN_ESR_BOFF) == 0u) {
        return 0u;                              /* 未处于bus-off */
    }

    can_bus_off_cnt++;

    /* 软件复位恢复: Stop进入初始化模式(顺带清TEC/REC错误计数),
     * Start退出重新加入总线并重开FIFO0接收中断(Stop会清IER) */
    (void)HAL_CAN_Stop(hcan);
    (void)HAL_CAN_Start(hcan);
    (void)HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    return 1u;
}

void can_handle_rx_frame(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    /* 取空FIFO0, 防止中断退出后立即重复进入(while而非if) */
    while (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) == HAL_OK) {
        can_rx_frame_cnt++;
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
