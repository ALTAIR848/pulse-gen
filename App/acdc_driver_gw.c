/**
 * @file    acdc_driver_gw.c
 * @brief   ACDC国网协议实现(移植自jxps-deep-osc, 原样保留)
 */
#include "acdc_driver_gw.h"
#include <string.h>
#include "utils.h"

//---------------------------模块命令/PDU类型（PF）--------------------------------
// 命令帧 PF
#define PF_REMOTE_CONTROL_CMD          0x01  // 遥控命令帧（固定分组模式）
#define PF_REMOTE_CONTROL_RESP         0x02  // 遥控应答帧（固定分组模式）
#define PF_GROUP_SETTING_CMD           0x03  // 分组设置命令帧（动态分组模式）
#define PF_GROUP_SETTING_RESP          0x04  // 分组设置应答帧（动态分组模式）
#define PF_REMOTE_CONTROL_CMD_DYN      0x05  // 遥控命令帧（动态分组模式）
#define PF_REMOTE_CONTROL_RESP_DYN     0x06  // 遥控应答帧（动态分组模式）
#define PF_SETPOINT_SETTING_CMD        0x80  // 定值设置命令帧
#define PF_SETPOINT_SETTING_RESP       0x81  // 定值设置应答帧
#define PF_SETPOINT_QUERY_CMD          0x82  // 定值查询命令帧
#define PF_SETPOINT_QUERY_RESP         0x83  // 定值查询应答帧

// 数据帧 PF
#define PF_TELEMETRY_1                 0x20  // 遥信遥测帧 1
#define PF_TELEMETRY_2                 0x21  // 遥信遥测帧 2

// 心跳帧 PF
#define PF_HEARTBEAT_POWER_CTRL        0x40  // 功率控制模块心跳帧
#define PF_HEARTBEAT_CHARGING_MODULE   0x41  // 充电模块心跳帧

//---------------------------遥控命令--------------------------------
// 控制字（Control Word）宏定义
#define CONTROL_WORD_CONTACTOR_CONNECTED        0X60    //接触器闭合
#define CONTROL_WORD_CONTACTOR_DISCONNECTED     0X00    //接触器断开

#define CONTROL_WORD_FAST_START         0x01  // 快速开机
#define CONTROL_WORD_STOP_CHARGE        0x02  // 停止充电
#define CONTROL_WORD_SOFT_START         0x03  // 软启开机
#define CONTROL_WORD_DISPLAY_ADDRESS    0x04  // 显示地址
#define CONTROL_WORD_PARAM_MODIFY       0x05  // 参数修改

// 电压输出范围选择
#define VOLTAGE_RANGE_LOW               0x00  // 低电压段（200V-500V）
#define VOLTAGE_RANGE_HIGH              0x01  // 高电压段（500V-1000V）

// 设备类型宏定义
#define DEVICE_TYPE_DC_CONTROLLER       0x01  // 直流充电控制器
#define DEVICE_TYPE_AC_CONTROLLER       0x02  // 交流充电控制器
#define DEVICE_TYPE_POWER_CTRL_MODULE   0x03  // 功率控制模块
#define DEVICE_TYPE_CHARGING_MODULE     0x04  // 充电模块
#define DEVICE_TYPE_SWITCH_MODULE       0x05  // 开关模块
#define DEVICE_TYPE_ENV_INFO_MODULE     0x06  // 环境信息采集模块


// 定值操作结果宏定义
#define SETPOINT_SUCCESS                0x00  // 操作成功
#define SETPOINT_NO_SUCH_VALUE          0x01  // 无该定值
#define SETPOINT_WRITE_FORBIDDEN        0x02  // 禁止写入
#define SETPOINT_WRITE_FAILED           0x03  // 写入失败
#define SETPOINT_OUT_OF_RANGE           0x04  // 给定越限


#define DATA_LENGTH_GW      8

typedef struct {
    uint8_t priority;
    uint8_t pdu_format;
    uint8_t target_addr;
    uint8_t source_addr;
    uint8_t data[DATA_LENGTH_GW];
} ACDC_CMD_GW;


static uint8_t acdc_control_gw(ACDC* acdc, float vol, float cur, uint8_t cmd);

static void acdc_receive_process_gw(ACDC_STATUS* acdc_status, ACDC_CMD_GW* acdc_cmd);

static void parse_acdc_data_gw(ACDC_CMD_GW* acdc_cmd, uint32_t header, uint8_t* data, uint32_t len);

static uint8_t acdc_send_cmd_data_gw(ACDC_CMD_GW acdc_cmd, CAN_SEND_FUNC can_send_func);


uint8_t acdc_heartbeat_gw(ACDC* acdc);

uint8_t acdc_turn_on_off_gw(ACDC* acdc);

uint8_t acdc_set_vol_cur_gw(ACDC* acdc);

void can_receive_process_gw(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length);


uint8_t acdc_init_gw(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func) {
    ACDC_STATUS* acdc_status = &acdc->status;
    ACDC_FUNC* acdc_func = &acdc->func;

    acdc_status->protocol = ACDC_PROTOCOL_GW;
    acdc_status->addr = addr;

    acdc_func->heartbeat = acdc_heartbeat_gw;
    acdc_func->turn_on_off = acdc_turn_on_off_gw;
    acdc_func->set_vol_cur = acdc_set_vol_cur_gw;
    acdc_func->receive_data = can_receive_process_gw;
    acdc_func->can_send_data = can_send_func;

    acdc_status->on_off = 0;
    acdc_turn_on_off_gw(acdc);
    return SUCCESS;
}

uint8_t acdc_heartbeat_gw(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    ACDC_CMD_GW acdc_cmd = {0};
    acdc_cmd.priority = 6;
    acdc_cmd.pdu_format = PF_HEARTBEAT_POWER_CTRL;
    acdc_cmd.source_addr = MCU_ADDR_DEFAULT_GW;
    acdc_cmd.target_addr = acdc_status->addr;
    memset(acdc_cmd.data, 0, DATA_LENGTH_GW);

    uint8_t result = acdc_send_cmd_data_gw(acdc_cmd, can_send_func);

    if (acdc_status->on_off == 1) {
        result |= acdc_control_gw(acdc, acdc_status->vol_set, acdc_status->cur_set, CONTROL_WORD_PARAM_MODIFY);
    }
    return result;
}

uint8_t acdc_turn_on_off_gw(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;

    if (acdc_status->on_off == 1) {
        return acdc_control_gw(acdc, acdc_status->vol_set, acdc_status->cur_set, CONTROL_WORD_FAST_START);
    } else {
        return acdc_control_gw(acdc, acdc_status->vol_set, acdc_status->cur_set, CONTROL_WORD_STOP_CHARGE);
    }
}

uint8_t acdc_set_vol_cur_gw(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    return acdc_control_gw(acdc, acdc_status->vol_set, acdc_status->cur_set, CONTROL_WORD_PARAM_MODIFY);
}

void can_receive_process_gw(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length) {
    ACDC_STATUS* acdc_status = &acdc->status;

    ACDC_CMD_GW acdc_cmd = {0};
    parse_acdc_data_gw(&acdc_cmd, header, data, length);

    uint8_t source_addr = acdc_cmd.source_addr;
    uint8_t target_addr = acdc_cmd.target_addr;

    if (source_addr != acdc_status->addr) {
        return;
    }
    if (target_addr != MCU_ADDR_DEFAULT_GW) {
        return;
    }
    acdc_receive_process_gw(&acdc->status, &acdc_cmd);
}

// CAN数据接收处理
static void acdc_receive_process_gw(ACDC_STATUS* acdc_status, ACDC_CMD_GW* acdc_cmd) {
    switch (acdc_cmd->pdu_format) {
        case PF_TELEMETRY_1:
            /*
            字节0-状态:
                Bit7 ~ Bit6： 工作状态   0x01 --- 待机状态 0x02 --- 工作状态
                Bit5： 0x01 --- 告警状态
                Bit4： 0x01 --- 故障状态
                Bit3：分组模式          0x00 --- 固定分组  0x01 --- 动态分组
                Bit2 ~ Bit0：预留
            字节1-告警故障:
                Bit7(23)：交流输入故障     0x00 -- 正常 0x01 --- 故障
                Bit6(22)：直流输出过压故障  0x00 -- 正常 0x01 --- 故障
                Bit5(21)：直流输出欠压故障  0x00 -- 正常 0x01 --- 故障
                Bit4(20)：过温故障        0x00 -- 正常 0x01 --- 故障
                Bit3(19)：直流输出短路故障  0x00 -- 正常 0x01 --- 故障
                Bit2(18)：风扇故障        0x00 -- 正常 0x01 --- 故障
                Bit1(17)：泄放故障        0x00 -- 正常 0x01 --- 故障
                Bit0(16)：其他故障        0x00 -- 正常 0x01 --- 故障
            */
            acdc_status->vol_out = (float)((acdc_cmd->data[3] << 8) | (acdc_cmd->data[2])) / 10.0f; //原始是0.1V
            acdc_status->cur_out = (float)((acdc_cmd->data[5] << 8) | (acdc_cmd->data[4])) / 100.0f; //原始是0.01A
            acdc_status->power_out = acdc_status->vol_out * acdc_status->cur_out / 1000.0f; //KW
            acdc_status->original_status = acdc_cmd->data[0] << 24 | acdc_cmd->data[1] << 16 | (acdc_status->
                original_status & 0xFFFF); //保留低16位
            acdc_status->error_status_sum |= error_convert(acdc_status->original_status, error_bit_map_gw, 16, 23);
            //状态字段忽略
            break;

        case PF_TELEMETRY_2:
            /*
            字节0-1 告警故障:
                Bit15：过温告警           0x00 -- 正常 0x01 --- 故障
                Bit14：输出过流告警        0x00 -- 正常 0x01 --- 故障
                Bit13：输入过压告警        0x00 -- 正常 0x01 --- 故障
                Bit12：输入欠压告警        0x00 -- 正常 0x01 --- 故障
                Bit11：输入缺相告警        0x00 -- 正常 0x01 --- 故障
                Bit10：通信故障           0x00 -- 正常 0x01 --- 故障
                Bit9：启动失败            0x00 -- 正常 0x01 --- 故障
                Bit8：关机失败            0x00 -- 正常 0x01 --- 故障
                Bit7：充电模块地址异常故障   0x00 -- 正常 0x01 --- 故障
                Bit6~ Bit0：预留
             */
            acdc_status->original_status = (acdc_status->original_status & 0xFFFF0000) | acdc_cmd->data[1] << 8 |
                acdc_cmd->data[0]; //保留高16位
            acdc_status->error_status_sum |= error_convert(acdc_status->original_status, error_bit_map_gw, 0, 15);
            break;

        default:
            break;
    }
}

static uint8_t acdc_control_gw(ACDC* acdc, float vol, float cur, uint8_t cmd) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    ACDC_CMD_GW acdc_cmd = {0};
    acdc_cmd.priority = 6;
    acdc_cmd.pdu_format = PF_REMOTE_CONTROL_CMD;
    acdc_cmd.source_addr = MCU_ADDR_DEFAULT_GW;
    acdc_cmd.target_addr = acdc_status->addr;

    acdc_cmd.data[0] = CONTROL_WORD_CONTACTOR_CONNECTED | cmd;

    acdc_cmd.data[1] = 0xFF;
    uint16_t set_vol = (uint16_t)(vol * 10.0f); //单位：0.1v
    uint16_t set_cur = (uint16_t)(cur * 100); //单位：0.01A

    acdc_cmd.data[2] = (uint8_t)(set_vol & 0xFF);
    acdc_cmd.data[3] = (uint8_t)(set_vol >> 8);

    acdc_cmd.data[4] = (uint8_t)(set_cur & 0xFF);
    acdc_cmd.data[5] = (uint8_t)(set_cur >> 8);
    //虚构的电池电压参数, 缺省不启动
    acdc_cmd.data[6] = (uint8_t)(set_vol & 0xFF);
    acdc_cmd.data[7] = (uint8_t)(set_vol >> 8);

    return acdc_send_cmd_data_gw(acdc_cmd, can_send_func);
}

// 数据分成两部分，标识符(即扩展桢id)和数据域
// 标识符    数据域
//  29位    8个字节
// 而标识符又分成了4个部分：
// 位数    28-26      23-16      15-8         7-0
// 定位  优先权(3位) PDU格式(8位) 目的地址(8位)  源地址(8位)
static void parse_acdc_data_gw(ACDC_CMD_GW* acdc_cmd, uint32_t header, uint8_t* data, uint32_t len) {
    acdc_cmd->priority = header >> 26 & 0x7;
    acdc_cmd->pdu_format = header >> 16 & 0xFF;
    acdc_cmd->target_addr = header >> 8 & 0xFF;
    acdc_cmd->source_addr = header & 0xFF;
    memcpy(acdc_cmd->data, data, len);
}

static uint8_t acdc_send_cmd_data_gw(ACDC_CMD_GW acdc_cmd, CAN_SEND_FUNC can_send_func) {
    uint32_t header = acdc_cmd.priority << 26 |
        acdc_cmd.pdu_format << 16 |
        acdc_cmd.target_addr << 8 |
        acdc_cmd.source_addr;
    return can_send_func(header, acdc_cmd.data, DATA_LENGTH_GW);
}
