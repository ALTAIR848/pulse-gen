/**
 * @file    acdc_driver.c
 * @brief   ACDC统一API实现(移植自jxps-deep-osc): 经函数指针分发到协议分支
 */
#include "acdc_driver.h"

uint8_t acdc_heartbeat(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    acdc->func.heartbeat(acdc);
    if (acdc_status->on_off == 0) {
        acdc_turn_on_off(acdc, 0);
    }
    return SUCCESS;
}

uint8_t acdc_turn_on_off(ACDC* acdc, uint8_t on_off) {
    ACDC_STATUS* acdc_status = &acdc->status;
    acdc_status->on_off = on_off;
    uint8_t result = acdc->func.turn_on_off(acdc);
    return result;
}

// 统一对电压电流功率的设置
// 功率是对功率的百分比进行设置
uint8_t acdc_set_vol_cur(ACDC* acdc, float vol, float cur, float power_p) {
    ACDC_STATUS* acdc_status = &acdc->status;
    acdc_status->vol_set = vol;
    acdc_status->cur_set = cur;
    acdc_status->power_p_set = power_p;
    return acdc->func.set_vol_cur(acdc);
}

uint8_t acdc_target_vol_cur(ACDC* acdc, float vol, float cur, float power_p) {
    acdc->status.vol_target = vol;
    acdc->status.cur_target = cur;
    acdc->status.power_p_target = power_p;
    return SUCCESS;
}

// 以某个电压值为判断条件
uint8_t acdc_is_stopped(ACDC* acdc) {
    float vol_out = acdc->status.vol_out;
    return vol_out < 10.0f ? 1 : 0;
}

void acdc_clean_dirty_data(ACDC* acdc) {
    ACDC_STATUS* acdc_status = &acdc->status;
    acdc_status->vol_out = 0;
    acdc_status->cur_out = 0;
    acdc_status->power_out = 0;
    acdc_status->input_l1 = 0;
    acdc_status->input_l2 = 0;
    acdc_status->input_l3 = 0;
    acdc_status->temperature = 0;
}
