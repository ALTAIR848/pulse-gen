/**
 * @file    utils.h
 * @brief   通用工具(移植自jxps-deep-osc, 裁剪: 仅保留acdc驱动用到的宏和函数)
 * @note    函数签名与osc保持一致, 便于后续从osc搬运其他模块时无需改动
 */
#ifndef __UTILS_H
#define __UTILS_H

#include <stdint.h>
#include <stddef.h>

/* 返回值约定(osc中隐式依赖, 此处显式定义) */
#ifndef SUCCESS
#define SUCCESS 0u
#endif
#ifndef FAIL
#define FAIL 1u
#endif

// kw -> w
#define KW_TO_W(x)        ((x) * 1000.0f)
// w -> kw
#define W_TO_KW(x)        ((x) / 1000.0f)
// duty 0-1 -> 0-100%
#define DUTY_TO_PERCENT(x) ((x) * 100.0f)
// duty 0-100% -> 0-1
#define PERCENT_TO_DUTY(x) ((x) / 100.0f)
// Hz -> kHz
#define HZ_TO_KHZ(x)    ((x) / 1000.0f)
// kHz -> Hz
#define KHZ_TO_HZ(x)    ((x) * 1000.0f)

// float四舍五入uint32, 注意最外层要用括号
#define ROUND_TO_UINT32(x) ((uint32_t)((x) + 0.5f))

#ifndef MIN
#define MIN(a, b)  (((a) < (b)) ? (a) : (b))
#endif

#ifndef MAX
#define MAX(a, b)  (((a) > (b)) ? (a) : (b))
#endif

#define P2U32_LE(PTR) ((PTR[3]<<24)|(PTR[2]<<16)|(PTR[1]<< 8)|PTR[0])
#define P2U16_LE(PTR) ((PTR[1]<<8)|PTR[0])

#define P2U32(PTR) ((PTR[0]<<24)|(PTR[1]<<16)|(PTR[2]<<8)|PTR[3])
#define P2U16(PTR) ((PTR[0]<<8)|(PTR[1]))

#define UINT8_TO_UINT32(a, b, c, d) (a|b<<8|c<<16|d<<24)

// 将x的y位设置1或者0
#define SET_BIT_1(x, y)  (x|=(1<<y))
#define SET_BIT_0(x, y)  (x&=~(1<<y))

#define GET_BIT(num, pos) ((num>>pos)&1)

uint32_t error_convert(uint32_t original_status, const int8_t* map, uint8_t start_bit, uint8_t end_bit);

uint32_t cal_total(const uint8_t* data, uint16_t count);

#endif /* __UTILS_H */
