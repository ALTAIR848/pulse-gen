/**
 * @file    utils.c
 * @brief   通用工具实现(移植自jxps-deep-osc, 裁剪: 仅保留acdc驱动用到的函数)
 */
#include "utils.h"

/**
 * @brief 按映射表把原始状态码转换为统一错误码
 * @param original_status 原始状态码
 * @param map             位映射表(-1=不映射)
 * @param start_bit       起始位
 * @param end_bit         结束位
 */
uint32_t error_convert(uint32_t original_status, const int8_t* map, uint8_t start_bit, uint8_t end_bit) {
    uint32_t error_sum = 0u;
    uint8_t new_bit;
    uint8_t i;

    for (i = start_bit; i <= end_bit; i++) {
        new_bit = (uint8_t)map[i];
        if (map[i] < 0) { // 小于0时不映射
            continue;
        }
        if ((original_status >> i) & 1u) {
            error_sum |= 1UL << new_bit;
        }
    }
    return error_sum;
}

/**
 * @brief 字节累加和
 */
uint32_t cal_total(const uint8_t* data, uint16_t count) {
    uint32_t total = 0u;
    uint16_t i;

    for (i = 0u; i < count; i++) {
        total += data[i];
    }
    return total;
}
