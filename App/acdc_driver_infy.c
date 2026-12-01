/**
 * @file    acdc_driver_infy.c
 * @brief   ACDC英飞源协议实现(移植自jxps-deep-osc)
 * @note    修正osc原笔误: init时protocol误写为ACDC_PROTOCOL_GW, 此处改为INFY
 */
#include "acdc_driver_infy.h"
#include "utils.h"
#include <string.h>


//错误码
#define ACDC_CODE_OK                 0x00    //正常
#define ACDC_CODE_ADDR_INVALID       0x01    //地址无效
#define ACDC_CODE_CMD_ERROR          0x02    //命令号异常
#define ACDC_CODE_DATA_ERROR         0x03    //数据信息异常
#define ACDC_CODE_STARTING           0x07    //启动中

//设备号
#define ACDC_DEVICE_ONE             0x0A   //单个模块或所有模块
#define ACDC_DEVICE_GROUP           0x0B   //分组模块

//模块命令
//---------------------------读命令--------------------------------
#define ACDC_CMD_READ_ALL_OUTPUT_VOL_CUR_FLOAT     0x01    //读取系统电压电流，浮点数
#define ACDC_CMD_READ_MOD_COUNT                    0x02    //模块数量
#define ACDC_CMD_READ_ONE_OUTPUT_VOL_CUR_FLOAT     0x03    //读取单个模块电压电流，浮点数,也可以用0x09命令(定点格式)
#define ACDC_CMD_READ_STATUS                       0x04    //读取单个模块温度状态等
#define ACDC_CMD_READ_INPUT_VOL                    0x06    //读取单个模块三相输入电压
#define ACDC_CMD_READ_ALL_OUTPUT_VOL_CUR_INT       0x08    //读取系统电压电流，整数，mV mA
#define ACDC_CMD_READ_ONE_OUTPUT_VOL_CUR_INT       0x09    //读取单个模块输出电压电流，整数，单位mV mA
#define ACDC_CMD_READ_MOD_LIMIT                    0x0A    //读取模块电压电流限制信息
#define ACDC_CMD_READ_MOD_CODE                     0x0B    //读取模块条码
#define ACDC_CMD_READ_MOD_INFO                     0x0C    //读取模块信息
//--------------------------写命令-----------------------------------
#define ACDC_CMD_SET_MOD_WALKIN                    0x13    //设置整流模块软启动使能
#define ACDC_CMD_SET_MOD_GREEN_LEN_BLINK           0x14    //设置绿色LED闪烁
#define ACDC_CMD_SET_MOD_GROUP_NUM                 0x16    //设置模块组号
#define ACDC_CMD_SET_MOD_CONST_POWER               0x17    //设置恒功率 补充参数
#define ACDC_CMD_SET_MOD_SLEEP                     0x19    //设置模块休眠
#define ACDC_CMD_SET_POWER_ON_OFF                  0x1A    //控制模块开关机
#define ACDC_CMD_SET_ONE_VOL_CUR                   0x1C    //设置单模块电压和电流

#define DATA_LENGTH_INFY 8

typedef struct {
    uint8_t error_code;
    uint8_t device_no;
    uint8_t cmd_no;
    uint8_t target_addr;
    uint8_t source_addr;
    uint8_t data[DATA_LENGTH_INFY];
} ACDC_CMD_INFY;


static uint8_t acdc_set_value_infy(uint8_t addr, float vol, float cur, CAN_SEND_FUNC can_send_func);

static uint8_t acdc_set_power_percent_infy(uint8_t addr, float percent, CAN_SEND_FUNC can_send_func);

static uint8_t acdc_send_cmd_empty_data_infy(uint8_t addr, uint8_t cmd, CAN_SEND_FUNC can_send_func);

static void acdc_receive_process_infy(ACDC_STATUS* acdc_status, ACDC_CMD_INFY* acdc_cmd);

static void parse_acdc_data_infy(ACDC_CMD_INFY* acdc_cmd, uint32_t extId, uint8_t* data, uint32_t len);

static uint8_t acdc_send_cmd_data_infy(ACDC_CMD_INFY* acdc_cmd, CAN_SEND_FUNC can_send_func);


uint8_t acdc_heartbeat_infy(ACDC* acdc);

uint8_t acdc_turn_on_off_infy(ACDC* acdc);

uint8_t acdc_set_vol_cur_infy(ACDC* acdc);

void can_receive_process_infy(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length);


uint8_t acdc_init_infy(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func) {
    ACDC_STATUS* acdc_status = &acdc->status;
    ACDC_FUNC* acdc_func = &acdc->func;

    acdc_status->protocol = ACDC_PROTOCOL_INFY;
    acdc_status->addr = addr;

    acdc_func->heartbeat = acdc_heartbeat_infy;
    acdc_func->turn_on_off = acdc_turn_on_off_infy;
    acdc_func->set_vol_cur = acdc_set_vol_cur_infy;
    acdc_func->receive_data = can_receive_process_infy;
    acdc_func->can_send_data = can_send_func;

    acdc_status->on_off = 0;
    acdc_turn_on_off_infy(acdc);
    return SUCCESS;
}

uint8_t acdc_heartbeat_infy(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    acdc_send_cmd_empty_data_infy(acdc_status->addr, ACDC_CMD_READ_INPUT_VOL, can_send_func);
    acdc_send_cmd_empty_data_infy(acdc_status->addr, ACDC_CMD_READ_STATUS, can_send_func);
    acdc_send_cmd_empty_data_infy(acdc_status->addr, ACDC_CMD_READ_ONE_OUTPUT_VOL_CUR_INT, can_send_func);
    return SUCCESS;
}

//开关机控制
uint8_t acdc_turn_on_off_infy(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    uint8_t control = 1;
    if (acdc_status->on_off == 1) {
        control = 0;
    }
    ACDC_CMD_INFY acdc_cmd = {0};
    acdc_cmd.device_no = ACDC_DEVICE_ONE;
    acdc_cmd.cmd_no = ACDC_CMD_SET_POWER_ON_OFF;
    acdc_cmd.source_addr = MCU_ADDR_INFY;
    acdc_cmd.target_addr = acdc->status.addr;
    memset(acdc_cmd.data, 0, DATA_LENGTH_INFY);
    acdc_cmd.data[0] = control;
    return acdc_send_cmd_data_infy(&acdc_cmd, can_send_func);
}

uint8_t acdc_set_vol_cur_infy(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;
    //功率控制
    if (acdc_status->power_p_set != 0) {
        acdc_set_power_percent_infy(acdc_status->addr, acdc_status->power_p_set, can_send_func);
    }
    return acdc_set_value_infy(acdc_status->addr, acdc_status->vol_set, acdc_status->cur_set, can_send_func);
}

void can_receive_process_infy(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length) {
    ACDC_STATUS* acdc_status = &acdc->status;

    ACDC_CMD_INFY acdc_cmd = {0};
    parse_acdc_data_infy(&acdc_cmd, header, data, length);

    uint8_t source_addr = acdc_cmd.source_addr;
    uint8_t target_addr = acdc_cmd.target_addr;
    if (source_addr != acdc_status->addr) {
        return;
    }
    if (target_addr != ACDC_ADDR_DEFAULT_INFY) {
        return;
    }
    acdc_receive_process_infy(acdc_status, &acdc_cmd);
}

// CAN数据接收处理
static void acdc_receive_process_infy(ACDC_STATUS* acdc_status, ACDC_CMD_INFY* acdc_cmd) {
    uint8_t cmd_no = acdc_cmd->cmd_no;
    switch (cmd_no) {
        case ACDC_CMD_READ_ONE_OUTPUT_VOL_CUR_INT:
            acdc_status->vol_out = P2U32(acdc_cmd->data) / 1000.0f;
            acdc_status->cur_out = P2U32((acdc_cmd->data + 4)) / 1000.0f;
            acdc_status->power_out = acdc_status->vol_out * acdc_status->cur_out / 1000.0f;
            break;

        case ACDC_CMD_READ_STATUS:
            /*
                        字节2                     字节1                 字节0
             Bit7 |23 模块PFC侧处于关机状态    |15 模块通信中断告警      |7
             Bit6 |22 输入过压告警            |14 WALK-IN 使能        |6
             Bit5 |21 输入欠压告警            |13 输出过压告警          |5 模块放电异常
             Bit4 |20 三相输入不平衡告警       |12 过温告警             |4 模块休眠
             Bit3 |19 三相输入缺相告警         |11 风扇故障告警         |3 输入或母线异常
             Bit2 |18 模块严重不均流           |10 模块保护告警         |2 模块内部通信故障
             Bit1 |17 模块 ID 重复            |9 模块故障告警         |1
             Bit0 |16 模块处于限功率状态        |8 模块DC侧处于关机状态  |0 输出短路
            */
            acdc_status->temperature = (int8_t)acdc_cmd->data[4];
            acdc_status->original_status = acdc_cmd->data[5] << 16 | acdc_cmd->data[6] << 8 | acdc_cmd->data[7];
            acdc_status->error_status_sum |= error_convert(acdc_status->original_status, error_bit_map_infy, 0, 23);
            break;

        case ACDC_CMD_READ_INPUT_VOL:
            acdc_status->input_l1 = (float)P2U16(acdc_cmd->data) / 10.0f;
            acdc_status->input_l2 = (float)P2U16((acdc_cmd->data + 2)) / 10.0f;
            acdc_status->input_l3 = (float)P2U16((acdc_cmd->data + 4)) / 10.0f;
            break;

        case ACDC_CMD_READ_ALL_OUTPUT_VOL_CUR_INT:
            break;

        case ACDC_CMD_SET_ONE_VOL_CUR:
            break;

        default:
            //测试回显，实际运行的时候不能打开，否则会造成环路，不停地来回发命令
            break;
    }
}

//设置电压电流
static uint8_t acdc_set_value_infy(uint8_t addr, float vol, float cur, CAN_SEND_FUNC can_send_func) {
    ACDC_CMD_INFY acdc_cmd = {0};
    acdc_cmd.cmd_no = ACDC_CMD_SET_ONE_VOL_CUR;
    acdc_cmd.device_no = ACDC_DEVICE_ONE;
    acdc_cmd.source_addr = MCU_ADDR_INFY;
    acdc_cmd.target_addr = addr;
    //比如要设置10V vol=10000
    //要设置2A    cur=2000
    uint32_t vol_set = (uint32_t)(vol * 1000);
    uint32_t cur_set = (uint32_t)(cur * 1000);
    //协议规定高字节先发，所以需要转换下
    uint8_t* pv = (uint8_t*)&vol_set;
    acdc_cmd.data[0] = *(pv + 3);
    acdc_cmd.data[1] = *(pv + 2);
    acdc_cmd.data[2] = *(pv + 1);
    acdc_cmd.data[3] = *pv;
    uint8_t* pc = (uint8_t*)&cur_set;
    acdc_cmd.data[4] = *(pc + 3);
    acdc_cmd.data[5] = *(pc + 2);
    acdc_cmd.data[6] = *(pc + 1);
    acdc_cmd.data[7] = *pc;

    return acdc_send_cmd_data_infy(&acdc_cmd, can_send_func);
}

//设置恒功率,不支持按分组控制
static uint8_t acdc_set_power_percent_infy(uint8_t addr, float percent, CAN_SEND_FUNC can_send_func) {
    ACDC_CMD_INFY acdc_cmd = {0};
    //       0202     xxF0   3F800000         3F800000
    // 固定头(区别下协议)       设置功率(浮点数)    默认功率
    acdc_cmd.device_no = 0x08;
    acdc_cmd.cmd_no = 0x02;
    acdc_cmd.source_addr = MCU_ADDR_INFY;
    acdc_cmd.target_addr = addr;
    float power_percent = percent;
    //协议规定高字节先发，所以需要转换下
    uint8_t* p = (uint8_t*)&power_percent;
    //固定四字节
    acdc_cmd.data[0] = *(p + 3);
    acdc_cmd.data[1] = *(p + 2);
    acdc_cmd.data[2] = *(p + 1);
    acdc_cmd.data[3] = *p;
    acdc_cmd.data[4] = 0x3F;
    acdc_cmd.data[5] = 0x80;
    acdc_cmd.data[6] = 0x00;
    acdc_cmd.data[7] = 0x00;

    return acdc_send_cmd_data_infy(&acdc_cmd, can_send_func);
}

//内部简化函数
static uint8_t acdc_send_cmd_empty_data_infy(uint8_t addr, uint8_t cmd, CAN_SEND_FUNC can_send_func) {
    ACDC_CMD_INFY acdc_cmd = {0};
    acdc_cmd.device_no = ACDC_DEVICE_ONE;
    acdc_cmd.cmd_no = cmd;
    acdc_cmd.source_addr = MCU_ADDR_INFY;
    acdc_cmd.target_addr = addr;
    memset(acdc_cmd.data, 0, DATA_LENGTH_INFY);
    return acdc_send_cmd_data_infy(&acdc_cmd, can_send_func);
}

// 数据分成两部分，标识符(即扩展桢id)和数据域
// 标识符    数据域
//  29位    8个字节
// 而标识符又分成了5个部分：
// 位数    26-28       22-25     16-21      8-15         0-7
// 定位  错误码(3位)  设备号(4位) 命令号(6位) 目的地址(8位)  源地址(8位)
// 设备号：用来确定协议之间的设备定义：
// 0xA(1010)-监控与单个整流模块之间的协议
// 0xB(1011)-监控与整组整流模块之间的协议（类似于单节点还是多节点）
static void parse_acdc_data_infy(ACDC_CMD_INFY* acdc_cmd, uint32_t extId, uint8_t* data, uint32_t len) {
    acdc_cmd->source_addr = extId & 0xFF;
    acdc_cmd->target_addr = extId >> 8 & 0xFF;
    acdc_cmd->cmd_no = extId >> 16 & 0x3F;
    acdc_cmd->device_no = extId >> 22 & 0xF;
    acdc_cmd->error_code = extId >> 26 & 0x7;
    memcpy(acdc_cmd->data, data, len);
}


static uint8_t acdc_send_cmd_data_infy(ACDC_CMD_INFY* acdc_cmd, CAN_SEND_FUNC can_send_func) {
    uint32_t header = acdc_cmd->error_code << 26 |
        acdc_cmd->device_no << 22 |
        acdc_cmd->cmd_no << 16 |
        acdc_cmd->target_addr << 8 |
        acdc_cmd->source_addr;
    return can_send_func(header, acdc_cmd->data, DATA_LENGTH_INFY);
}
