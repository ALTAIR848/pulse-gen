/**
 * @file    pulse.h
 * @brief   脉冲参数模块: 模式管理 + 按模式独立参数 + 行模型 + 编辑封装(不碰硬件)
 */
#ifndef __PULSE_H
#define __PULSE_H

#include <stdint.h>

/* ---- 模式 ---- */
typedef enum
{
    PULSE_MODE_DUAL = 0,        /* 双脉冲 */
    PULSE_MODE_PWM,             /* PWM */
    PULSE_MODE_CLEAR_SINGLE,    /* 清零+单脉冲 */
    PULSE_MODE_COUNT
} pulse_mode_t;

/* PWM 通道(全局索引): T3为主,T4为从
 * 可用通道: TIM3 CH1(PA6)/CH3(PB0)/CH4(PB1), TIM4 CH1(PB6)/CH2(PB7)/CH3(PB8)
 * (TIM3_CH2=PA7 与 TIM4_CH4=PB9 板上不可用)
 */
typedef enum
{
    PULSE_CH_TIM3_C1 = 0,
    PULSE_CH_TIM3_C3,
    PULSE_CH_TIM3_C4,
    PULSE_CH_TIM4_C1,
    PULSE_CH_TIM4_C2,
    PULSE_CH_TIM4_C3,
    PULSE_CH_COUNT
} pulse_ch_idx_t;

#define PULSE_TIM_COUNT     2u
#define PULSE_FREQ_MIN      1u
#define PULSE_FREQ_MAX      100000u
#define PULSE_DA_FREQ_MAX   500000u /* TIM2_CH4(DA)频率上限: 72MHz/500kHz=144 ticks */
#define PULSE_DUTY_MAX      10000u  /* 占空比万分比: 1=0.01%, 0~10000(=100%) */
#define PULSE_PHASE_MAX     99u     /* 相位 0~99% */

/* PWM 通道参数 */
typedef struct
{
    uint8_t enabled;        /* 勾选 */
    uint16_t duty_bp;       /* 占空比万分比: 1=0.01%, 0~10000 */
    uint8_t phase_pct;      /* 0~99 */
} pulse_ch_t;

/* 参数集(按模式独立保存) */
typedef struct
{
    pulse_mode_t mode;
    uint8_t pwm_enabled;                    /* PWM模式总使能 0/1 */
    uint8_t pwm_sync;                       /* T2/T3同步: 1=共用一个频率(T2主,T3从) */
    uint32_t freq_hz[PULSE_TIM_COUNT];      /* PWM: 每个TIM一个频率 */
    pulse_ch_t ch[PULSE_CH_COUNT];          /* PWM: 通道参数 */

    /* 双脉冲模式 */
    uint32_t dual_p1_us;                    /* 脉冲1宽度 */
    uint32_t dual_gap_us;                   /* 两脉冲间隔 */
    uint32_t dual_p2_us;                    /* 脉冲2宽度 */

    /* 清零+单脉冲模式 */
    uint8_t cs_enabled;                     /* 清零信号使能(进模式默认OFF, 切出自动OFF) */
    uint32_t cs_freq_hz;                    /* 清零脉冲频率 */
    uint32_t cs_clrw_us;                    /* 清零脉冲宽度 */
    uint32_t cs_clri_us;                    /* 清零脉冲间隔 */
    uint32_t cs_pulse_us;                   /* 触发后的单脉冲宽度 */
    uint32_t cs_da_freq_hz;                 /* TIM2_CH4(DA) PWM频率 */
    uint16_t cs_da_duty_bp;                 /* TIM2_CH4(DA) 占空比万分比 1=0.01% */

    /* ACDC电源控制(三模式通用, 挂在Mode行下) */
    uint8_t acdc_en;                        /* ACDC控制勾选: 0=不显示设置行(不持久化) */
    uint8_t acdc_on;                        /* ACDC开关机: 0=关机(不持久化, 上电默认关机) */
    uint16_t acdc_vol_x10;                  /* 电压给定 0.1V: 2000=200.0V */
    uint16_t acdc_cur_x100;                 /* 电流给定 0.01A: 500=5.00A */
    uint16_t acdc_pwr_x100;                 /* 功率给定 0.01KW: 100=1.00KW */
    uint16_t acdc_start_timer_s;            /* 启动倒计时秒数: 0=不使能(立即输出) */
    uint16_t acdc_stop_timer_s;             /* 关闭倒计时秒数: 0=不使能(无动作) */
} pulse_param_t;

/* ---- 主页行模型(显示与编辑共用) ---- */
typedef enum
{
    PULSE_ROW_MODE = 0,     /* 模式行(主页第一行) */
    PULSE_ROW_PWM_EN,       /* PWM: 总使能(布尔, 确认直接翻转) */
    PULSE_ROW_CHSEL,        /* PWM: 通道选择入口 */
    PULSE_ROW_TIM_FREQ,     /* PWM: TIM频率, idx=tim(0/1) */
    PULSE_ROW_CH_DUTY,      /* PWM: 通道占空比, idx=通道全局索引 */
    PULSE_ROW_CH_PHASE,     /* PWM: 通道相位, idx=通道全局索引 */
    PULSE_ROW_DUAL_P1,      /* 双脉冲: 脉冲1宽度us */
    PULSE_ROW_DUAL_GAP,     /* 双脉冲: 间隔us */
    PULSE_ROW_DUAL_P2,      /* 双脉冲: 脉冲2宽度us */
    PULSE_ROW_CS_EN,        /* 清零+单脉冲: 清零信号使能(布尔, 确认直接翻转) */
    PULSE_ROW_CS_FREQ,      /* 清零+单脉冲: 频率Hz */
    PULSE_ROW_CS_CLRW,      /* 清零+单脉冲: 清零脉冲宽度us */
    PULSE_ROW_CS_CLRI,      /* 清零+单脉冲: 清零间隔us */
    PULSE_ROW_CS_PULSE,     /* 清零+单脉冲: 脉冲宽度us */
    PULSE_ROW_CS_DA_FREQ,   /* 清零+单脉冲: TIM2_CH4(DA) 频率Hz */
    PULSE_ROW_CS_DA_DUTY,   /* 清零+单脉冲: TIM2_CH4(DA) 占空比 */
    PULSE_ROW_ACDC_EN,      /* ACDC: 功能勾选(布尔, 确认直接翻转) */
    PULSE_ROW_ACDC_VOL,     /* ACDC: 电压给定V(编辑) */
    PULSE_ROW_ACDC_CUR,     /* ACDC: 电流给定A(编辑) */
    PULSE_ROW_ACDC_PWR,     /* ACDC: 功率给定KW(编辑) */
    PULSE_ROW_ACDC_SW,      /* ACDC: 电源开关(布尔, 确认直接翻转) */
    PULSE_ROW_ACDC_TIMER_START,  /* ACDC: 启动倒计时秒数(编辑, 0=立即输出) */
    PULSE_ROW_ACDC_TIMER_STOP,   /* ACDC: 关闭倒计时秒数(编辑, 0=无动作) */
    PULSE_ROW_TRIGGER       /* 触发脉冲(动作行, 确认一次触发一次) */
} pulse_row_type_t;

#define PULSE_PAGE_MAX_ROWS 32u

typedef struct
{
    uint8_t count;
    struct
    {
        uint8_t type;       /* pulse_row_type_t */
        uint8_t idx;        /* TIM_FREQ: tim索引; DUTY/PHASE: 通道索引 */
    } row[PULSE_PAGE_MAX_ROWS];
} pulse_page_t;

/* ---- 编辑信息(编辑子页用) ---- */
typedef struct
{
    const char *name;       /* 参数名, 如 "Freq T1" / "Duty T1C1" */
    const char *unit;       /* "Hz" / "%" / "V" */
    uint32_t value;
    uint32_t min;
    uint32_t max;
    uint8_t bp;             /* 1=值/范围按万分比显示(xx.xx, 兼容占空比) */
    uint8_t dec;            /* 小数位数: 0=整数 1=x.x 2=x.xx (定点数显示) */
} pulse_edit_info_t;

/* ---- API ---- */
void pulse_param_init(void);
const pulse_param_t *pulse_param_get(void);
void pulse_param_set_mode(pulse_mode_t m);      /* 只切模式, 各模式参数互不影响 */
void pulse_ch_toggle(uint8_t ch_idx);           /* 通道勾选翻转 */
void pulse_pwm_toggle(void);                    /* PWM总使能翻转 */
void pulse_sync_toggle(void);                   /* T2/T3频率同步翻转 */
void pulse_cs_toggle(void);                     /* 清零信号使能翻转 */
void pulse_cs_disable(void);                    /* 清零信号强制禁用(切出模式时) */
void pulse_acdc_toggle(void);                   /* ACDC功能勾选翻转 */
void pulse_acdc_disable(void);                  /* ACDC强制关闭(切模式/设通道时) */
void pulse_acdc_sw_toggle(void);                /* ACDC电源开关翻转(仅勾选后有效) */
uint8_t pulse_acdc_sw_get(void);                /* 读取电源开关目标态 */
void pulse_acdc_power_off(void);                /* 只关电源(清acdc_on+倒计时), 保留勾选 */

void pulse_build_main_page(pulse_page_t *page); /* 按当前模式生成主页行列表 */
const char *pulse_mode_name(pulse_mode_t m);
const char *pulse_ch_name(uint8_t ch_idx);      /* 短名 T1C1 */
const char *pulse_ch_name_full(uint8_t ch_idx); /* 全名 TIM1_CH1 */

uint8_t pulse_begin_edit(uint8_t row_type, uint8_t idx, pulse_edit_info_t *info); /* 1=成功 */
void pulse_edit_step(int8_t dir, uint32_t mult); /* 编辑中修改值: ±(1*mult), 钳制 */
uint32_t pulse_edit_value(void);                /* 当前编辑中的值(刷新显示用) */
void pulse_edit_cancel(void);                   /* 取消, 恢复进入编辑前的值 */
void pulse_edit_commit(void);                   /* 保存(值已实时生效, 预留FLASH写入点) */

void pulse_param_save(void);                    /* FLASH掉电保存(自动在各参数变更点调用) */
uint8_t pulse_param_load(void);                 /* FLASH加载, 返回1=载入有效数据 0=用默认值 */

void pulse_trigger_fire(void);                  /* 触发脉冲请求(硬件未实现前仅计数) */
uint32_t pulse_trigger_count(void);             /* 累计触发次数 */

/* ---- ACDC双倒计时 + 待执行动作(纯软件, 运行时状态不持久化) ---- */
typedef enum
{
    PULSE_PEND_NONE = 0,
    PULSE_PEND_PWM_ENABLE,      /* 延迟执行: 使能PWM */
    PULSE_PEND_DUAL_FIRE,       /* 延迟执行: 双脉冲触发 */
    PULSE_PEND_CS_FIRE          /* 延迟执行: 清零+单脉冲触发 */
} pulse_pending_t;

/* 启动倒计时: 使能时延迟输出, 归零后由main执行pending动作 */
void pulse_start_timer_begin(void);
uint8_t pulse_start_timer_tick(void);           /* 返回1=本次归零 */
uint16_t pulse_start_timer_left(void);
uint8_t pulse_start_timer_running(void);

/* 关闭倒计时: 使能时归零后关PWM+ACDC */
void pulse_stop_timer_begin(void);
uint8_t pulse_stop_timer_tick(void);
uint16_t pulse_stop_timer_left(void);
uint8_t pulse_stop_timer_running(void);

/* 两个倒计时统一清除 + 待执行动作管理 */
void pulse_timers_clear(void);
void pulse_pending_set(pulse_pending_t act);
pulse_pending_t pulse_pending_get(void);
void pulse_pending_clear(void);

#endif /* __PULSE_H */
