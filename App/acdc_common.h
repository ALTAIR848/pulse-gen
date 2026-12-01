/**
 * @file    acdc_common.h
 * @brief   ACDC模块公共定义(移植自jxps-deep-osc): 统一结构体/函数指针/错误码映射
 */
#ifndef __ACDC_COMMON_H
#define __ACDC_COMMON_H

#include <stdint.h>

#define ACDC_PROTOCOL_GW      0   // 国网
#define ACDC_PROTOCOL_INFY    1   // 英飞源
#define ACDC_PROTOCOL_TH      2   // 通合
#define ACDC_PROTOCOL_NXR     3   // 永联
#define ACDC_PROTOCOL_DA      10  // PWM转DA

#define MAX_ACDC_ERROR_BITS 32

/* 返回值约定(osc中为隐式依赖, 此处显式定义) */
#ifndef SUCCESS
#define SUCCESS 0u
#endif
#ifndef FAIL
#define FAIL 1u
#endif

typedef struct ACDC ACDC;
typedef uint8_t (*CAN_SEND_FUNC)(uint32_t header, uint8_t* data, uint32_t length);
typedef void (*RECEIVE_PROCESS)(ACDC* acdc, uint32_t header, uint8_t* data, uint32_t length);

typedef struct {
    //--------------------初始化参数------------------------
    uint8_t addr;
    uint8_t protocol; // 协议

    //----------------------给定---------------------------
    uint8_t on_off; // 开关机设定  0=off 1=on
    float vol_set; // 模块电压  V
    float cur_set; // 模块电流  A
    float power_p_set; // 模板限功率比例设定 0-1
    // 用户将来实现自定义的恒压恒流
    float vol_target; // 目标电压  V
    float cur_target; // 目标电流  A
    float power_p_target; // 目标功率比例设定 0-1
    //----------------------------------------------------

    //----------------------返回---------------------------
    uint32_t original_status; // 原始状态码 用来排查问题，不做其他逻辑
    uint32_t error_status_sum; // 错误状态码汇总
    // 错误状态码以国网协议以及bit位为参考，其他协议需要映射，第31位表示未映射上的错误类型

    float vol_out; // 模块输出电压  V
    float cur_out; // 模块输出电流  A
    float power_out; // 输出功率     KW

    int8_t temperature; // 模块温度为 8 位有符号数，显示范围-128°C --127°C。
    float input_l1; // 模块输入l1相电压
    float input_l2; // 模块输入l2相电压
    float input_l3; // 模块输入l3相电压
    //-------------------------------------------------------
} ACDC_STATUS;

typedef struct {
    uint32_t rx_time;
    uint32_t rx_counter;
    uint32_t rx_freq;
    uint32_t rx_error;
    uint32_t tx_counter;
    uint32_t tx_freq;
    uint32_t tx_error;
} COMM_STATUS;

typedef struct {
    uint8_t (*heartbeat)(ACDC* acdc);
    uint8_t (*turn_on_off)(ACDC* acdc);
    uint8_t (*set_vol_cur)(ACDC* acdc);
    RECEIVE_PROCESS receive_data;
    CAN_SEND_FUNC can_send_data;
} ACDC_FUNC;

// 统一函数功能集合
typedef struct ACDC {
    ACDC_STATUS status;
    COMM_STATUS comm;
    ACDC_FUNC func;
} ACDC;

extern const char* acdc_error_map[MAX_ACDC_ERROR_BITS];

extern const int8_t error_bit_map_gw[MAX_ACDC_ERROR_BITS];

extern const int8_t error_bit_map_infy[MAX_ACDC_ERROR_BITS];

extern const int8_t error_bit_map_th[MAX_ACDC_ERROR_BITS];

extern const int8_t error_bit_map_nxr[MAX_ACDC_ERROR_BITS];

#endif // __ACDC_COMMON_H
