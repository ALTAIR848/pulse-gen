/**
 * @file    acdc_driver_th.c
 * @brief   ACDC通合协议实现(移植自jxps-deep-osc)
 * @note    修正osc原笔误: init时protocol误写为ACDC_PROTOCOL_GW, 此处改为TH
 */
#include "acdc_driver_th.h"
#include <string.h>
#include "utils.h"


#define TH_RX_M_C_1 0x01
#define TH_RX_M_C_2 0x02
#define TH_RX_M_C_3 0x0B
#define TH_RX_M_C_4 0x91

#define TH_TX_C_M_1 0x03
#define TH_TX_C_M_2 0x04
#define TH_TX_C_M_3 0x05
#define TH_TX_C_M_4 0xAA
#define TH_TX_C_M_12 0x90

#define DATA_LENGTH_TH      8

typedef struct {
    uint8_t priority;
    uint8_t pdu_format;
    uint8_t target_addr;
    uint8_t source_addr;
    uint8_t data[DATA_LENGTH_TH];
} ACDC_CMD_TH;


static uint8_t acdc_control_th(uint8_t addr, uint8_t control, CAN_SEND_FUNC can_send_func);

static uint8_t acdc_set_value_th(uint8_t addr, float vol, float cur, CAN_SEND_FUNC can_send_func);

static void acdc_receive_process_th(ACDC_STATUS* acdc_status, ACDC_CMD_TH* acdc_cmd);

static void parse_acdc_data_th(ACDC_CMD_TH* acdc_cmd, uint32_t header, uint8_t* data, uint32_t len);

static uint8_t acdc_send_cmd_data_th(ACDC_CMD_TH* acdc_cmd, CAN_SEND_FUNC can_send_func);


uint8_t acdc_heartbeat_th(ACDC* acdc);

uint8_t acdc_turn_on_off_th(ACDC* acdc);

uint8_t acdc_set_vol_cur_th(ACDC* acdc);

void can_receive_process_th(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length);


uint8_t acdc_init_th(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func) {
    ACDC_STATUS* acdc_status = &acdc->status;
    ACDC_FUNC* acdc_func = &acdc->func;

    acdc_status->protocol = ACDC_PROTOCOL_TH;
    acdc_status->addr = addr;

    acdc_func->heartbeat = acdc_heartbeat_th;
    acdc_func->turn_on_off = acdc_turn_on_off_th;
    acdc_func->set_vol_cur = acdc_set_vol_cur_th;
    acdc_func->receive_data = can_receive_process_th;
    acdc_func->can_send_data = can_send_func;

    acdc_status->on_off = 0;
    acdc_turn_on_off_th(acdc);
    return SUCCESS;
}

uint8_t acdc_heartbeat_th(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    ACDC_CMD_TH acdc_cmd = {0};
    acdc_cmd.priority = 6;
    acdc_cmd.pdu_format = TH_TX_C_M_3;
    acdc_cmd.source_addr = MCU_ADDR_TH;
    acdc_cmd.target_addr = acdc_status->addr;
    acdc_send_cmd_data_th(&acdc_cmd, can_send_func);
    return SUCCESS;
}

uint8_t acdc_turn_on_off_th(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    if (acdc_status->on_off == 1) {
        return acdc_control_th(acdc_status->addr, 1, can_send_func);
    } else {
        return acdc_control_th(acdc_status->addr, 0, can_send_func);
    }
}

uint8_t acdc_set_vol_cur_th(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    return acdc_set_value_th(acdc_status->addr, acdc_status->vol_set, acdc_status->cur_set, can_send_func);
}

void can_receive_process_th(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length) {
    ACDC_STATUS* acdc_status = &acdc->status;

    ACDC_CMD_TH acdc_cmd = {0};
    parse_acdc_data_th(&acdc_cmd, header, data, (uint8_t)length);


    uint8_t source_addr = acdc_cmd.source_addr;
    uint8_t target_addr = acdc_cmd.target_addr;

    if (source_addr != acdc_status->addr) {
        return;
    }
    if (target_addr != MCU_ADDR_TH) {
        return;
    }

    acdc_receive_process_th(acdc_status, &acdc_cmd);
}

static void acdc_receive_process_th(ACDC_STATUS* acdc_status, ACDC_CMD_TH* acdc_cmd) {
    switch (acdc_cmd->pdu_format) {
        case TH_RX_M_C_1:
            /*
            字节5-6 告警故障:
                Bit0: 模块输入欠压
                Bit1: 模块输入缺相
                Bit2: 模块输入过压
                Bit3: 模块输出过压
                Bit4: 模块输出过流
                Bit5: 模块温度过高
                Bit6: 模块风扇故障
                Bit7: 模块硬件故障
                Bit8：母线异常
                Bit9：SCI 通信异常
                Bit10：泄放故障
                Bit11：PFC 异常关机
                Bit12：输出欠压告警
                Bit13：输出过压告警
                Bit14：高温限功率
                Bit15：短路故障
            字节7 PFC故障：
                Bit0: 输入过流故障
                Bit1: 市电频率故障
                Bit2: 市电不平衡故障
                Bit3: DCTz 故障
                Bit4: 地址冲突
                Bit5: 母线偏压
                Bit6: 相位异常故障
                Bit7: 母线过压故障
            */
            acdc_status->vol_out = (float)((acdc_cmd->data[2] << 8) | (acdc_cmd->data[1])) / 10.0f; //原始是0.1V
            acdc_status->cur_out = (float)((acdc_cmd->data[4] << 8) | (acdc_cmd->data[3])) / 100.0f; //原始是0.01A
            acdc_status->power_out = acdc_status->vol_out * acdc_status->cur_out / 1000.0f; //KW
            acdc_status->original_status &= acdc_cmd->data[7] << 16 | acdc_cmd->data[6] << 8 | acdc_cmd->data[5];
            acdc_status->error_status_sum |= error_convert(acdc_status->original_status, error_bit_map_th, 0, 23);
            break;

        case TH_RX_M_C_2:
            break;

        case TH_RX_M_C_3:
            acdc_status->input_l1 = (float)((acdc_cmd->data[1] << 8) | (acdc_cmd->data[0])) / 10.0f; //原始是0.1V
            acdc_status->input_l2 = (float)((acdc_cmd->data[3] << 8) | (acdc_cmd->data[2])) / 10.0f; //原始是0.1V
            acdc_status->input_l3 = (float)((acdc_cmd->data[5] << 8) | (acdc_cmd->data[4])) / 10.0f; //原始是0.1V
            acdc_status->temperature = (int8_t)((acdc_cmd->data[7] << 8) | (acdc_cmd->data[6]));
            break;

        case TH_RX_M_C_4:
            /*
            字节2-3 告警故障:
                Bit0: 前级停波
                Bit1: 热插拔故障
                Bit2: CAN 通信超时
                Bit3: 预留
                Bit4: 继电器动作故障
                Bit5: 预留
                Bit6: 内部器件过温
                Bit7: 进风口温度过温
                Bit8: 输入限功率
                Bit9: 过温限功率
                Bit10: 切换泄放异常
            */
            {
                const uint16_t err = (uint16_t)(acdc_cmd->data[3] << 8) | acdc_cmd->data[2];
                // 清除状态的的第 24~31 位
                acdc_status->original_status &= ~(0xFFu << 24);
                // 设置映射位
                acdc_status->original_status |= ((err >> 0) & 0x01) << 24; // bit 0 → 24
                acdc_status->original_status |= ((err >> 1) & 0x01) << 25; // bit 1 → 25
                acdc_status->original_status |= ((err >> 2) & 0x01) << 26; // bit 2 → 26
                acdc_status->original_status |= ((err >> 4) & 0x01) << 27; // bit 4 → 27
                acdc_status->original_status |= ((err >> 6) & 0x01) << 28; // bit 6 → 28
                acdc_status->original_status |= ((err >> 7) & 0x01) << 29; // bit 7 → 29
                // bit 8 ∨ bit 9 → 30
                if (((err >> 8) & 0x01) | ((err >> 9) & 0x01)) {
                    acdc_status->original_status |= (1u << 30);
                }
                // bit 10 → 31
                acdc_status->original_status |= ((err >> 10) & 0x01) << 31;

                acdc_status->error_status_sum |= error_convert(acdc_status->original_status, error_bit_map_th, 24, 31);
            }
            break;

        default:
            break;
    }
}

static uint8_t acdc_control_th(uint8_t addr, uint8_t control, CAN_SEND_FUNC can_send_func) {
    ACDC_CMD_TH acdc_cmd = {0};
    acdc_cmd.priority = 2;
    acdc_cmd.pdu_format = TH_TX_C_M_1;
    acdc_cmd.source_addr = MCU_ADDR_TH;
    acdc_cmd.target_addr = addr;

    acdc_cmd.data[0] = 0xFF;
    acdc_cmd.data[1] = 0xFF;
    acdc_cmd.data[2] = 0xFF;
    if (control == 0) {
        acdc_cmd.data[3] = 0xAA; //开机
    } else {
        acdc_cmd.data[3] = 0x55; //关机
    }

    return acdc_send_cmd_data_th(&acdc_cmd, can_send_func);
}

static uint8_t acdc_set_value_th(uint8_t addr, float vol, float cur, CAN_SEND_FUNC can_send_func) {
    ACDC_CMD_TH acdc_cmd = {0};
    acdc_cmd.priority = 4;
    acdc_cmd.pdu_format = TH_TX_C_M_2;
    acdc_cmd.source_addr = MCU_ADDR_TH;
    acdc_cmd.target_addr = addr;

    acdc_cmd.data[0] = 0xFF;
    acdc_cmd.data[1] = 0xFF;
    acdc_cmd.data[2] = 0xFF;
    acdc_cmd.data[3] = 0x00;

    const uint16_t set_vol = (uint16_t)(vol * 10); //单位：0.1v
    const uint16_t set_cur = (uint16_t)(cur * 100); //单位：0.01A

    acdc_cmd.data[4] = (uint8_t)(set_vol & 0xFF);
    acdc_cmd.data[5] = (uint8_t)(set_vol >> 8);

    acdc_cmd.data[6] = (uint8_t)(set_cur & 0xFF);
    acdc_cmd.data[7] = (uint8_t)(set_cur >> 8);

    return acdc_send_cmd_data_th(&acdc_cmd, can_send_func);
}

static void parse_acdc_data_th(ACDC_CMD_TH* acdc_cmd, uint32_t header, uint8_t* data, uint32_t len) {
    acdc_cmd->priority = header >> 26 & 0x7;
    acdc_cmd->pdu_format = header >> 16 & 0xFF;
    acdc_cmd->target_addr = header >> 8 & 0xFF;
    acdc_cmd->source_addr = header & 0xFF;
    memcpy(acdc_cmd->data, data, len);
}

static uint8_t acdc_send_cmd_data_th(ACDC_CMD_TH* acdc_cmd, CAN_SEND_FUNC can_send_func) {
    uint32_t header = acdc_cmd->priority << 26 |
        acdc_cmd->pdu_format << 16 |
        acdc_cmd->target_addr << 8 |
        acdc_cmd->source_addr;
    return can_send_func(header, acdc_cmd->data, DATA_LENGTH_TH);
}
