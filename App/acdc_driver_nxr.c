/**
 * @file    acdc_driver_nxr.c
 * @brief   ACDC永联协议实现(移植自jxps-deep-osc)
 * @note    修正osc原笔误: init时protocol误写为ACDC_PROTOCOL_GW, 此处改为NXR
 */
#include "acdc_driver_nxr.h"
#include <string.h>
#include "utils.h"


//PROTNO定义 - 根据手册需要设置合适的值，默认使用0x060
#define PROTNO_DEFAULT              0x060

// 功能码定义
#define ACDC_FUNC_READ              0x10    // 读取模块数据
#define ACDC_FUNC_WRITE             0x03    // 设置模块参数

// 返回值类型
#define ACDC_RESP_FLOAT             0x41    // 返回浮点数
#define ACDC_RESP_INT               0x42    // 返回整型
#define ACDC_RESP_STATUS            0xF0    // 正常
#define ACDC_RESP_ERROR             0xF2    // 设置失败

// ==================== 读寄存器定义 ====================
#define READ_MODULE_VOLTAGE         0x0001  // 模块电压(浮点)
#define READ_MODULE_CURRENT         0x0002  // 模块电流(浮点)
#define READ_MODULE_CURRENT_LIMIT   0x0003  // 模块限流点(浮点)
#define READ_DC_TEMP                0x0004  // DC板温度(浮点)
#define READ_INPUT_VOLTAGE          0x0005  // 输入电压(浮点)
#define READ_AMBIENT_TEMP           0x000B  // 环境温度(浮点)
#define READ_A_PHASE_VOLTAGE        0x000C  // A相电压(浮点)
#define READ_B_PHASE_VOLTAGE        0x000D  // B相电压(浮点)
#define READ_C_PHASE_VOLTAGE        0x000E  // C相电压(浮点)
#define READ_RATED_POWER            0x0011  // 额定功率(浮点)
#define READ_RATED_CURRENT          0x0012  // 额定电流(浮点)
#define READ_ALARM_STATUS           0x0040  // 告警状态(整型)
#define READ_GROUP_DIP_ADDR         0x0043  // 组号和拨码地址(整型)
#define READ_INPUT_POWER            0x0048  // 输入功率(整型)
#define READ_SERIAL_NO_LOW          0x0054  // 序列号低位(整型)
#define READ_SERIAL_NO_HIGH         0x0055  // 序列号高位(整型)
#define READ_DCDC_VERSION           0x0056  // DCDC版本号(整型)
#define READ_PFC_VERSION            0x0057  // PFC版本号(整型)

// ==================== 设置寄存器定义 ====================
#define SET_OUTPUT_CURRENT          0x001B  // 输出电流设置值(整型)
#define SET_GROUP_NUM               0x001E  // 组号(整型)
#define SET_ADDR_MODE               0x001F  // 地址分配方式(整型)
#define SET_OUTPUT_POWER            0x0020  // 输出功率(浮点)
#define SET_OUTPUT_VOLTAGE          0x0021  // 输出电压设置(浮点)
#define SET_CURRENT_LIMIT           0x0022  // 限流点设置(浮点)
#define SET_ON_OFF                  0x0030  // 开关机(整型)
#define SET_OVP_RESET               0x0031  // 过压复位(整型)
#define SET_OVP_RELATE              0x003E  // 输出过压保护关联(整型)
#define SET_SHORT_RESET             0x0044  // 短路复位(整型)
#define SET_INPUT_MODE              0x0046  // 输入模式(整型)

// 开关机值
#define POWER_ON                    0x00000000
#define POWER_OFF                   0x00010000

// 地址分配方式
#define ADDR_MODE_AUTO              0x00000000  // 自动分配
#define ADDR_MODE_DIP               0x00100000  // 拨码设置(默认)

// 输入模式
#define INPUT_MODE_AC               0x00000001  // 交流模式(默认)
#define INPUT_MODE_DC               0x00000002  // 直流模式

// 告警状态位定义
#define ALARM_FAULT                 0x00000001  // 模块故障(红指示灯)
#define ALARM_PROTECT               0x00000002  // 模块保护(黄指示灯)
#define ALARM_SCI_COMM              0x00000008  // 模块内部SCI通信故障
#define ALARM_INPUT_MODE_ERROR      0x00000010  // 输入模式检测错误
#define ALARM_INPUT_MODE_MISMATCH   0x00000020  // 输入模式不匹配
#define ALARM_DCDC_OV               0x00000080  // DCDC过压
#define ALARM_PFC_VOLT_ABNORMAL     0x00000100  // PFC电压异常
#define ALARM_AC_OV                 0x00000200  // 交流过压
#define ALARM_AC_UV                 0x00004000  // 交流欠压
#define ALARM_CAN_COMM              0x00010000  // CAN通信故障
#define ALARM_UNBALANCE             0x00020000  // 模块不均衡
#define ALARM_DCDC_OFF              0x00400000  // DCDC关机状态 1:关机
#define ALARM_POWER_LIMIT           0x00800000  // 模块限功率
#define ALARM_TEMP_LIMIT            0x01000000  // 温度限功率
#define ALARM_AC_LIMIT              0x02000000  // 交流限功率
#define ALARM_FAN_FAULT             0x08000000  // 风扇故障
#define ALARM_DCDC_SHORT            0x10000000  // DCDC短路
#define ALARM_DCDC_OT               0x40000000  // DCDC过温
#define ALARM_DCDC_OVP              0x80000000  // DCDC输出过压

#define DATA_LENGTH_NXR             8

typedef struct {
    uint16_t protno;                // PROTNO (9 bits, 使用uint16_t存储)
    uint8_t ptp;                    // PTP位
    uint8_t target_addr;            // 目的地址
    uint8_t source_addr;            // 源地址
    uint8_t group;                  // 组号
    uint8_t data[DATA_LENGTH_NXR];
} ACDC_CMD_NXR;


static uint8_t acdc_read_reg_nxr(uint8_t addr, uint16_t reg, CAN_SEND_FUNC can_send_func);

static uint8_t acdc_write_reg_nxr(uint8_t addr, uint16_t reg, uint32_t data, CAN_SEND_FUNC can_send_func);

static void acdc_receive_process_nxr(ACDC_STATUS *acdc_status, ACDC_CMD_NXR *cmd_data);

static void parse_acdc_data_nxr(ACDC_CMD_NXR *acdc_cmd, uint32_t extId, uint8_t *data, uint32_t len);

static uint32_t acdc_send_cmd_data_nxr(ACDC_CMD_NXR *acdc_cmd, CAN_SEND_FUNC can_send_func);


uint8_t acdc_heartbeat_nxr(ACDC* acdc);

uint8_t acdc_turn_on_off_nxr(ACDC* acdc);

uint8_t acdc_set_vol_cur_nxr(ACDC* acdc);

void can_receive_process_nxr(ACDC* acdc, uint32_t header, uint8_t *data, uint32_t length);


uint8_t acdc_init_nxr(ACDC* acdc, uint8_t addr, CAN_SEND_FUNC can_send_func) {
    ACDC_STATUS* acdc_status = &acdc->status;
    ACDC_FUNC* acdc_func = &acdc->func;

    acdc_status->protocol = ACDC_PROTOCOL_NXR;
    acdc_status->addr = addr;

    acdc_func->heartbeat = acdc_heartbeat_nxr;
    acdc_func->turn_on_off = acdc_turn_on_off_nxr;
    acdc_func->set_vol_cur = acdc_set_vol_cur_nxr;
    acdc_func->receive_data = can_receive_process_nxr;
    acdc_func->can_send_data = can_send_func;

    acdc_status->on_off = 0;
    acdc_turn_on_off_nxr(acdc);
    return SUCCESS;
}

uint8_t acdc_heartbeat_nxr(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;
    //心跳读取关键数据：电压、电流、额定功率、状态、温度、三相电压、额定电流等
    acdc_read_reg_nxr(acdc_status->addr, READ_MODULE_VOLTAGE, can_send_func);
    acdc_read_reg_nxr(acdc_status->addr, READ_MODULE_CURRENT, can_send_func);
    acdc_read_reg_nxr(acdc_status->addr, READ_ALARM_STATUS, can_send_func);
    acdc_read_reg_nxr(acdc_status->addr, READ_AMBIENT_TEMP, can_send_func);
    acdc_read_reg_nxr(acdc_status->addr, READ_A_PHASE_VOLTAGE, can_send_func);
    acdc_read_reg_nxr(acdc_status->addr, READ_B_PHASE_VOLTAGE, can_send_func);
    acdc_read_reg_nxr(acdc_status->addr, READ_C_PHASE_VOLTAGE, can_send_func);
    return SUCCESS;
}

uint8_t acdc_turn_on_off_nxr(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    //修正开关机逻辑：acdc_status->on_off=1表示开机，=0表示关机
    uint32_t on_off_value = (acdc_status->on_off == 1) ? POWER_ON : POWER_OFF;
    return acdc_write_reg_nxr(acdc_status->addr, SET_ON_OFF, on_off_value, can_send_func);
}

uint8_t acdc_set_vol_cur_nxr(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    CAN_SEND_FUNC can_send_func = acdc->func.can_send_data;

    uint8_t ret = SUCCESS;
    uint32_t data = 0;

    //设置输出电压, 浮点数
    data = *(uint32_t *) &acdc_status->vol_set;
    ret |= acdc_write_reg_nxr(acdc_status->addr, SET_OUTPUT_VOLTAGE, data, can_send_func);

    //设置电流，整数，输出电流*1024倍
    data = (uint32_t) (acdc_status->cur_set * 1024);
    ret |= acdc_write_reg_nxr(acdc_status->addr, SET_OUTPUT_CURRENT, data, can_send_func);

    //设置输出功率, 功率百分比, 浮点数，0~1.0
    if (acdc_status->power_p_set != 0) {
        data = *(uint32_t *) &acdc_status->power_p_set;
        ret |= acdc_write_reg_nxr(acdc_status->addr, SET_OUTPUT_POWER, data, can_send_func);
    }

    return ret;
}

void can_receive_process_nxr(ACDC* acdc, uint32_t header, uint8_t *data, uint32_t length) {
    ACDC_STATUS* acdc_status = &acdc->status;

    ACDC_CMD_NXR acdc_cmd = {0};
    parse_acdc_data_nxr(&acdc_cmd, header, data, length);

    uint8_t source_addr = acdc_cmd.source_addr;
    uint8_t target_addr = acdc_cmd.target_addr;

    if (source_addr != acdc_status->addr) {
        return;
    }
    if (target_addr != MCU_ADDR_NXR) {
        return;
    }

    acdc_receive_process_nxr(acdc_status, &acdc_cmd);
}

//数据接收处理
static void acdc_receive_process_nxr(ACDC_STATUS *acdc_status, ACDC_CMD_NXR *cmd_data) {
    uint8_t status = cmd_data->data[1];
    uint16_t reg = P2U16((cmd_data->data + 2));
    uint32_t value = P2U32((cmd_data->data + 4));

    //只处理正常响应
    if (status != ACDC_RESP_STATUS) {
        return;
    }

    switch (reg) {
        //========== 读寄存器响应处理 ==========
        case READ_MODULE_VOLTAGE:
            acdc_status->vol_out = *(float *) &value;
            break;

        case READ_MODULE_CURRENT:
            acdc_status->cur_out = *(float *) &value;
            //取得电流后, 顺便计算功率
            acdc_status->power_out = acdc_status->vol_out * acdc_status->cur_out / 1000.0f;
            break;

        case READ_ALARM_STATUS:
            acdc_status->original_status = value;
            acdc_status->error_status_sum |= error_convert(acdc_status->original_status, error_bit_map_nxr, 0, 31);
            break;

        case READ_AMBIENT_TEMP:
            acdc_status->temperature = (int8_t) (*(float *) &value);
            break;

        case READ_A_PHASE_VOLTAGE:
            acdc_status->input_l1 = *(float *) &value;
            break;

        case READ_B_PHASE_VOLTAGE:
            acdc_status->input_l2 = *(float *) &value;
            break;

        case READ_C_PHASE_VOLTAGE:
            acdc_status->input_l3 = *(float *) &value;
            break;

        default:
            break;
    }
}

//发送CAN命令
static uint8_t acdc_send_cmd_nxr(uint8_t addr, uint8_t func, uint16_t reg, uint32_t value, CAN_SEND_FUNC can_send_func) {

    ACDC_CMD_NXR cmd_data = {0};

    cmd_data.protno = PROTNO_DEFAULT;
    cmd_data.ptp = 1;  //1表示点到点通信
    cmd_data.target_addr = addr;
    cmd_data.source_addr = MCU_ADDR_NXR;
    cmd_data.group = 0;  //默认组号

    //填充数据域
    cmd_data.data[0] = func;                    //功能码
    cmd_data.data[1] = 0x00;                    //保留
    cmd_data.data[2] = (reg >> 8) & 0xFF;       //寄存器编号高字节
    cmd_data.data[3] = reg & 0xFF;              //寄存器编号低字节

    //数据固定4字节，按照高字节先发(大端序)
    uint8_t *p = (uint8_t *) &value;
    cmd_data.data[4] = p[3];
    cmd_data.data[5] = p[2];
    cmd_data.data[6] = p[1];
    cmd_data.data[7] = p[0];

    return acdc_send_cmd_data_nxr(&cmd_data, can_send_func);
}

//读寄存器
static uint8_t acdc_read_reg_nxr(uint8_t addr, uint16_t reg, CAN_SEND_FUNC can_send_func) {
    return acdc_send_cmd_nxr(addr, ACDC_FUNC_READ, reg, 0, can_send_func);
}

//写寄存器
static uint8_t acdc_write_reg_nxr(uint8_t addr, uint16_t reg, uint32_t data, CAN_SEND_FUNC can_send_func) {
    return acdc_send_cmd_nxr(addr, ACDC_FUNC_WRITE, reg, data, can_send_func);
}

// 29位ID布局如下:
// bit28-20: PROTNO (9 bits)
// bit19:    PTP (1 bit)
// bit18-11: DSTADDR (8 bits)
// bit10-3:  SRCADDR (8 bits)
// bit2-0:   Group (3 bits)
static void parse_acdc_data_nxr(ACDC_CMD_NXR* acdc_cmd, uint32_t extId, uint8_t* data, uint32_t len) {
    acdc_cmd->protno = (extId >> 20) & 0x1FF;
    acdc_cmd->ptp = (extId >> 19) & 0x01;
    acdc_cmd->target_addr = (extId >> 11) & 0xFF;
    acdc_cmd->source_addr = (extId >> 3) & 0xFF;
    acdc_cmd->group = extId & 0x07;
    memcpy(acdc_cmd->data, data, len);
}

static uint32_t acdc_send_cmd_data_nxr(ACDC_CMD_NXR* acdc_cmd, CAN_SEND_FUNC can_send_func) {
    uint32_t header = (acdc_cmd->protno & 0x1FF) << 20 |
        (acdc_cmd->ptp & 0x01) << 19 |
        (acdc_cmd->target_addr & 0xFF) << 11 |
        (acdc_cmd->source_addr & 0xFF) << 3 |
        (acdc_cmd->group & 0x07);
    return can_send_func(header, acdc_cmd->data, DATA_LENGTH_NXR);
}
