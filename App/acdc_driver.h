/**
 * @file    acdc_driver.h
 * @brief   ACDC统一API(移植自jxps-deep-osc): 对上层屏蔽协议差异
 */
#ifndef __ACDC_DRIVER_H
#define __ACDC_DRIVER_H

#include "acdc_common.h"

// 最小电压由出厂设置决定
#define MIN_CUR   0.5f            // 0.5A
#define MIN_POWER 0.02f           // 最小功率 kw
// 缓慢控制时单次调节的值
#define MIN_VOL_STEP 1            // 电压调整最小单位1V
#define MIN_CUR_STEP 0.1f         // 电流最小调节0.1A
#define MIN_POWER_P_STEP 0.01f    // 功率调整最小单位0.02kw 20kw的千分之一
#define MAX_POWER_P   1.0f

#define MIN_VOL_DET   0.05f       // 最小电压误差
#define MIN_CUR_DET   0.05f       // 最小电流误差
#define MIN_POWER_DET 0.01f       // 最小功率误差

#define ERROR_VOL 100.0f          // 错误电压
#define MIN_CMP_VOL 50.0f         // 回差电压
#define MIN_DET_VOL 20.0f         // 串联电压不平衡阈值

uint8_t acdc_heartbeat(ACDC* acdc);
// 开关机
uint8_t acdc_turn_on_off(ACDC* acdc, uint8_t on_off);
// 设置电压电流 即时生效
uint8_t acdc_set_vol_cur(ACDC* acdc, float vol, float cur, float power_p);
// 不即时生效，用于缓慢调节
uint8_t acdc_target_vol_cur(ACDC* acdc, float vol, float cur, float power_p);

uint8_t acdc_is_stopped(ACDC* acdc);

void acdc_clean_dirty_data(ACDC* acdc);

#endif // __ACDC_DRIVER_H
