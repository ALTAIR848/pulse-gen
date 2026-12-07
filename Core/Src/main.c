/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "pulse.h"
#include "key.h"
#include "display.h"
#include "pwm.h"
#include "can_app.h"
#include "can_driver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define LED0_ON()       HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET)
#define LED0_OFF()      HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET)
#define LED0_BLINK()    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin)

#define LED1_ON()       HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET)
#define LED1_OFF()      HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET)
#define LED1_BLINK()    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin)

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint32_t g_last_tick = 0;          /* 上次1秒任务执行时刻 */
static uint32_t g_uptime_s = 0;           /* 开机以来的秒数 */
static char g_line[160];                  /* 串口打印缓冲 */

/* UI 状态机 */
typedef enum
{
  UI_HOME_BROWSE = 0,                     /* 主页浏览: 上下移动光标 */
  UI_HOME_MODESEL,                        /* 主页模式滚动选择 */
  UI_CH_PAGE,                             /* 通道选择子页 */
  UI_EDIT_PAGE                            /* 数值编辑子页 */
} ui_state_t;

static ui_state_t g_ui_state = UI_HOME_BROWSE;
static pulse_page_t g_page;               /* 主页行列表 */
static uint8_t g_cursor = 0;              /* 主页光标(页面行索引) */
static uint8_t g_scroll_top = 0;          /* 主页列表滚动起点 */
static uint8_t g_ch_cursor = 0;           /* 通道子页光标(0=Back,1~6通道,7=Sync) */
static uint8_t g_ch_scroll = 0;           /* 通道子页滚动起点 */
static pulse_edit_info_t g_edit_info;     /* 编辑子页信息 */
static uint8_t g_edit_row_type = 0;       /* 正在编辑的行类型(区分ACDC/PWM参数) */
static pulse_mode_t g_mode_backup;        /* 进入模式选择前的备份 */
static pwm_req_t g_pwm_req;               /* PWM 启动请求(编辑/启停时组装) */
static uint8_t g_display_dirty = 1;       /* 需要刷新显示 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief  从业务参数组装 PWM 启动请求
 */
static void build_pwm_req(void)
{
  const pulse_param_t *p = pulse_param_get();
  uint8_t i;

  g_pwm_req.sync = p->pwm_sync;
  g_pwm_req.freq_hz[0] = p->freq_hz[0];
  g_pwm_req.freq_hz[1] = p->freq_hz[1];

  for (i = 0u; i < PWM_CH_TOTAL; i++)
  {
    g_pwm_req.ch_en[i] = p->ch[i].enabled;
    g_pwm_req.ch_duty[i] = p->ch[i].duty_bp;
    g_pwm_req.ch_phase[i] = p->ch[i].phase_pct;
  }
}

/**
 * @brief  停止 PWM 输出并同步 PWMEn 标志(UI 显示一致)
 */
static void pwm_out_stop(void)
{
  pwm_stop();
  pwm_da_stop();        /* DA(TIM2_CH4)仅在CS模式输出, 通用停机路径一并关断 */

  if (pulse_param_get()->pwm_enabled)
  {
    pulse_pwm_toggle();     /* 置 OFF */
  }

  pulse_cs_disable();       /* 清零信号同步禁用(切模式/进子页时UI一致) */
}

/**
 * @brief  尝试启动清零+单脉冲输出(校验失败不动作)
 * @return 1=已应用, 0=校验失败
 */
static uint8_t cs_out_apply(void)
{
  const pulse_param_t *p = pulse_param_get();

  if (pwm_cs_validate(p->cs_freq_hz, p->cs_clrw_us, p->cs_clri_us, p->cs_pulse_us) == 0u)
  {
    printf("CS apply: validate FAIL (F=%lu ClrW=%lu ClrI=%lu Pulse=%lu)\r\n",
           (unsigned long)p->cs_freq_hz, (unsigned long)p->cs_clrw_us,
           (unsigned long)p->cs_clri_us, (unsigned long)p->cs_pulse_us);
    return 0u;
  }

  pwm_cs_apply(p->cs_freq_hz, p->cs_clrw_us, p->cs_clri_us, p->cs_pulse_us,
               p->cs_enabled);
  return 1u;
}

/**
 * @brief  按CS模式参数启动DA(PWM1 on TIM2_CH4)
 */
static void da_out_apply(void)
{
  const pulse_param_t *p = pulse_param_get();

  if (pwm_da_validate(p->cs_da_freq_hz, p->cs_da_duty_bp) == 0u)
  {
    printf("DA apply: validate FAIL (F=%lu D=%u)\r\n",
           (unsigned long)p->cs_da_freq_hz, (unsigned)p->cs_da_duty_bp);
    return;
  }

  pwm_da_apply(p->cs_da_freq_hz, p->cs_da_duty_bp);
}

/**
 * @brief  切模式后按新模式启动输出: CS模式即应用(时基常驻), 其他模式不自动开
 * @note   调用前应已 pwm_out_stop() 或刚上电(cs_enabled不持久化, load已清零), 故CS进入时ClrEn=OFF, CH1静默
 */
static void main_mode_output_enter(void)
{
  if (pulse_param_get()->mode == PULSE_MODE_CLEAR_SINGLE)
  {
    (void)cs_out_apply();   /* 进CS模式即启动T3时基(ClrEn=OFF时CH1静默,仍可触发单脉冲) */
    da_out_apply();         /* 同时启动DA(PWM1), 与T3/T4时基独立 */
  }
}

/**
 * @brief  尝试启动 PWM 输出: 校验失败不动作(配置恒为可启动合法态)
 */
static void pwm_out_start(void)
{
  build_pwm_req();

  if (pwm_validate(&g_pwm_req) == 0u)
  {
    printf("PWM start: validate FAIL (freq=%lu/%luHz sync=%u)\r\n",
           (unsigned long)g_pwm_req.freq_hz[0],
           (unsigned long)g_pwm_req.freq_hz[1], g_pwm_req.sync);
    return;
  }

  if (pwm_apply(&g_pwm_req))
  {
    printf("PWM start OK: F=%luHz sync=%u CEN3=%u CEN4=%u\r\n",
           (unsigned long)g_pwm_req.freq_hz[0], g_pwm_req.sync,
           (unsigned)((TIM3->CR1 & TIM_CR1_CEN) != 0u),
           (unsigned)((TIM4->CR1 & TIM_CR1_CEN) != 0u));
    if (!pulse_param_get()->pwm_enabled)
    {
      pulse_pwm_toggle();   /* 置 ON */
    }
  }
  else
  {
    printf("PWM start: apply FAIL\r\n");
  }
}

/**
 * @brief  执行一个输出动作(底层, 立即执行, 不含ACDC倒计时逻辑)
 */
static void output_action_exec(pulse_pending_t act)
{
  const pulse_param_t *p = pulse_param_get();
  uint8_t acted = 0u;     /* 动作是否真正执行成功(失败则不启动关闭倒计时) */

  switch (act)
  {
    case PULSE_PEND_PWM_ENABLE:
      pwm_out_start();
      acted = 1u;         /* 配置恒为可启动合法态, 视为已执行 */
      break;

    case PULSE_PEND_DUAL_FIRE:
      if (pwm_fire_dual(p->dual_p1_us, p->dual_gap_us, p->dual_p2_us))
      {
        pulse_trigger_fire();
        acted = 1u;
      }
      else
      {
        printf(">> Dual fire FAIL (busy/resolution)\r\n");
      }
      break;

    case PULSE_PEND_CS_FIRE:
      if (pwm_cs_fire())
      {
        pulse_trigger_fire();
        acted = 1u;
      }
      else
      {
        printf(">> CS fire FAIL (ClrEn off / busy)\r\n");
      }
      break;

    default:
      break;
  }

  /* 串联: 动作真正执行后才启动关闭倒计时(Tup→动作→Tdn→关机) */
  if (acted && (p->acdc_stop_timer_s > 0u))
  {
    pulse_stop_timer_begin();
    printf(">> Stop timer started in %us\r\n", (unsigned)p->acdc_stop_timer_s);
  }
}

/**
 * @brief  请求一个输出动作: 处理ACDC开机/关闭倒计时, 并按启动倒计时决定立即或延迟执行
 * @note   "触发脉冲/使能PWM"事件统一入口。
 *         启动倒计时Tup>0(使能): 若ACDC勾选则立即开机预热, 装填pending, 归零后才执行动作。
 *         启动倒计时Tup=0(不使能): 立即执行动作, 不自动开机(即便ACDC已勾选也不开)。
 *         关闭倒计时Tdn与Tup串联, 由output_action_exec在动作真正执行后启动。
 */
static void output_action_request(pulse_pending_t act)
{
  const pulse_param_t *p = pulse_param_get();

  /* 启动倒计时: 使能则延迟执行, 否则立即执行 */
  if (p->acdc_start_timer_s > 0u)
  {
    /* 仅启动倒计时使能时才开机预热: ACDC勾选且未开机则立即开机 */
    if (p->acdc_en && !p->acdc_on)
    {
      pulse_acdc_sw_toggle();   /* 置开机标志(当前必为OFF) */
      can_app_acdc_on(p->acdc_vol_x10, p->acdc_cur_x100, p->acdc_pwr_x100);
    }

    pulse_pending_set(act);
    pulse_start_timer_begin();
    printf(">> Action scheduled in %us\r\n", (unsigned)p->acdc_start_timer_s);
  }
  else
  {
    /* Tup=0: 立即执行动作, 不自动开ACDC */
    output_action_exec(act);
  }
}

/**
 * @brief  按住时长映射为编辑步进倍率: 短按=1, 按住2s后=10, 5s后=100
 */
static uint32_t edit_step_mult(key_id_t id)
{
  uint32_t hold = key_hold_ms(id);

  if (hold >= 5000u)
  {
    return 100u;
  }

  if (hold >= 2000u)
  {
    return 10u;
  }

  return 1u;
}

/**
 * @brief  重建主页行列表并钳制光标/滚动位置
 */
static void main_rebuild_page(void)
{
  pulse_build_main_page(&g_page);

  if (g_cursor >= g_page.count)
  {
    g_cursor = (uint8_t)(g_page.count - 1u);
  }
}

/**
 * @brief  主页列表滚动跟随光标: 4行窗口, 所有行(含模式行)同权滚动
 */
static void main_fix_scroll(void)
{
  if (g_page.count <= 4u)
  {
    g_scroll_top = 0u;
    return;
  }

  if (g_scroll_top > (uint8_t)(g_page.count - 4u))
  {
    g_scroll_top = (uint8_t)(g_page.count - 4u);
  }

  if (g_cursor < g_scroll_top)
  {
    g_scroll_top = g_cursor;
  }

  if (g_cursor > (uint8_t)(g_scroll_top + 3u))
  {
    g_scroll_top = (uint8_t)(g_cursor - 3u);
  }
}

/**
 * @brief  通道子页滚动跟随光标(4行窗口, 5行内容)
 */
static void ch_fix_scroll(void)
{
  if (g_ch_cursor < g_ch_scroll)
  {
    g_ch_scroll = g_ch_cursor;
  }

  if (g_ch_cursor > (uint8_t)(g_ch_scroll + 3u))
  {
    g_ch_scroll = (uint8_t)(g_ch_cursor - 3u);
  }
}

/**
 * @brief  关闭ACDC电源(若开机中), 保留勾选, 清除倒计时/待执行动作
 * @note   切模式/设通道/关闭倒计时到点 统一走这里。勾选态acdc_en保留(已持久化),
 *         仅清开机态与运行态; 页面行数不变, 只更新SW/倒计时显示。
 */
static void acdc_all_off(void)
{
  const pulse_param_t *p = pulse_param_get();

  if (p->acdc_on)
  {
    can_app_acdc_off();
  }

  pulse_acdc_power_off();    /* 清 acdc_on + 两个倒计时 + pending, 保留 acdc_en */
}

/**
 * @brief  把当前ACDC设定值下发到电源(仅勾选且开机时)
 */
static void acdc_apply_current(void)
{
  const pulse_param_t *p = pulse_param_get();

  if (p->acdc_en && p->acdc_on)
  {
    can_app_acdc_apply_set(p->acdc_vol_x10, p->acdc_cur_x100, p->acdc_pwr_x100);
  }
}

/**
 * @brief  处理一个按键事件(电视遥控式交互)
 *  主页浏览: 上/下移动光标; 确认: 模式行进滚动选择, CHSel进通道子页, 数值行进编辑子页
 *  模式选择: 上/下实时切换模式(各模式参数独立), 短按确认锁定, 长按取消恢复
 *  通道子页: 确认直接翻转勾选, Back行确认返回; 长按确认也返回
 *  编辑子页: 上/下改值, 短按确认保存返回, 长按确认取消恢复
 */
static void ui_handle_event(key_event_t ev, key_id_t id)
{
  uint8_t move = (ev == KEY_EVENT_DOWN) || (ev == KEY_EVENT_REPEAT);

  switch (g_ui_state)
  {
    case UI_HOME_BROWSE:
      if (move && id == KEY_ID_UP)
      {
        g_cursor = (g_cursor == 0u)
                   ? (uint8_t)(g_page.count - 1u) : (uint8_t)(g_cursor - 1u);
        main_fix_scroll();
      }
      else if (move && id == KEY_ID_DOWN)
      {
        g_cursor = (g_cursor >= (uint8_t)(g_page.count - 1u))
                   ? 0u : (uint8_t)(g_cursor + 1u);
        main_fix_scroll();
      }
      else if (id == KEY_ID_CONFIRM && ev == KEY_EVENT_RELEASE_SHORT)
      {
        uint8_t type = g_page.row[g_cursor].type;

        if (type == (uint8_t)PULSE_ROW_MODE)
        {
          g_mode_backup = pulse_param_get()->mode;
          g_ui_state = UI_HOME_MODESEL;
        }
        else if (type == (uint8_t)PULSE_ROW_ACDC_EN)
        {
          /* ACDC功能勾选: ON=展开设置行(电源保持关), OFF=收起并关机 */
          uint8_t was_on = pulse_acdc_sw_get();

          pulse_acdc_toggle();     /* 内部: 取消勾选会清 acdc_on/倒计时 */

          if (was_on && !pulse_param_get()->acdc_en)
          {
            can_app_acdc_off();    /* 取消勾选时若开机中则发关机帧 */
          }

          main_rebuild_page();     /* 行数随勾选变化 */
          main_fix_scroll();
        }
        else if (type == (uint8_t)PULSE_ROW_ACDC_SW)
        {
          /* 电源开关: ON=下发设定值后开机, OFF=关机 */
          const pulse_param_t *pa = pulse_param_get();

          pulse_acdc_sw_toggle();

          if (pulse_param_get()->acdc_on)
          {
            can_app_acdc_on(pa->acdc_vol_x10, pa->acdc_cur_x100, pa->acdc_pwr_x100);
          }
          else
          {
            can_app_acdc_off();
          }
        }
        else if (type == (uint8_t)PULSE_ROW_CHSEL)
        {
          /* 进通道子页前禁用输出(用户约定: 退出后保持停止, 手动PWMEn恢复) */
          pwm_out_stop();
          acdc_all_off();       /* 设置通道必关ACDC */
          g_ch_cursor = 0u;
          g_ch_scroll = 0u;
          g_ui_state = UI_CH_PAGE;
        }
        else if (type == (uint8_t)PULSE_ROW_PWM_EN)
        {
          /* 布尔项: 确认直接翻转; ON=统一动作请求(含ACDC开机/双倒计时/延迟执行) */
          if (!pulse_param_get()->pwm_enabled)
          {
            output_action_request(PULSE_PEND_PWM_ENABLE);
          }
          else
          {
            pwm_out_stop();
          }
        }
        else if (type == (uint8_t)PULSE_ROW_CS_EN)
        {
          /* ClrEn: 仅控制CH1清零波形是否输出, 不动T3时基(常驻)和单脉冲触发.
           * ON=输出PWM1清零波形, OFF=CH1恒低静默; 切换时T3继续运行 */
          pulse_cs_toggle();
          pwm_cs_set_clr_output(pulse_param_get()->cs_enabled);
        }
        else if (type == (uint8_t)PULSE_ROW_TIM_FREQ ||
                 type == (uint8_t)PULSE_ROW_CH_DUTY ||
                 type == (uint8_t)PULSE_ROW_CH_PHASE ||
                 type == (uint8_t)PULSE_ROW_DUAL_P1 ||
                 type == (uint8_t)PULSE_ROW_DUAL_GAP ||
                 type == (uint8_t)PULSE_ROW_DUAL_P2 ||
                 type == (uint8_t)PULSE_ROW_CS_FREQ ||
                 type == (uint8_t)PULSE_ROW_CS_CLRW ||
                 type == (uint8_t)PULSE_ROW_CS_CLRI ||
                 type == (uint8_t)PULSE_ROW_CS_PULSE ||
                 type == (uint8_t)PULSE_ROW_CS_DA_FREQ ||
                 type == (uint8_t)PULSE_ROW_CS_DA_DUTY ||
                 type == (uint8_t)PULSE_ROW_ACDC_VOL ||
                 type == (uint8_t)PULSE_ROW_ACDC_CUR ||
                 type == (uint8_t)PULSE_ROW_ACDC_PWR ||
                 type == (uint8_t)PULSE_ROW_ACDC_TIMER_START ||
                 type == (uint8_t)PULSE_ROW_ACDC_TIMER_STOP)
        {
          g_edit_row_type = type;

          if (pulse_begin_edit(type, g_page.row[g_cursor].idx, &g_edit_info))
          {
            g_ui_state = UI_EDIT_PAGE;
          }
        }
        else if (type == (uint8_t)PULSE_ROW_TRIGGER)
        {
          /* 触发脉冲: 统一走动作请求(含ACDC开机/双倒计时/延迟执行) */
          const pulse_param_t *pp = pulse_param_get();

          if (pp->mode == PULSE_MODE_DUAL)
          {
            output_action_request(PULSE_PEND_DUAL_FIRE);
          }
          else if (pp->mode == PULSE_MODE_CLEAR_SINGLE)
          {
            output_action_request(PULSE_PEND_CS_FIRE);
          }
          else
          {
            pulse_trigger_fire();   /* 其他模式: 计数桩 */
          }
        }
      }
      break;

    case UI_HOME_MODESEL:
      if (move && id == KEY_ID_UP)
      {
        pulse_mode_t old_mode = pulse_param_get()->mode;

        pulse_param_set_mode((pulse_mode_t)((pulse_param_get()->mode + PULSE_MODE_COUNT - 1u) % PULSE_MODE_COUNT));

        /* 切模式必停输出(含PWMEn标志复位, UI一致) */
        if (pulse_param_get()->mode != old_mode)
        {
          pwm_out_stop();
          acdc_all_off();   /* 切模式必关ACDC */
          main_mode_output_enter();   /* 进CS模式即启动T3时基(ClrEn=OFF时CH1静默) */
        }

        main_rebuild_page();
        main_fix_scroll();
      }
      else if (move && id == KEY_ID_DOWN)
      {
        pulse_mode_t old_mode = pulse_param_get()->mode;

        pulse_param_set_mode((pulse_mode_t)((pulse_param_get()->mode + 1u) % PULSE_MODE_COUNT));

        if (pulse_param_get()->mode != old_mode)
        {
          pwm_out_stop();
          acdc_all_off();   /* 切模式必关ACDC */
          main_mode_output_enter();   /* 进CS模式即启动T3时基(ClrEn=OFF时CH1静默) */
        }

        main_rebuild_page();
        main_fix_scroll();
      }
      else if (id == KEY_ID_CONFIRM && ev == KEY_EVENT_RELEASE_SHORT)
      {
        /* 锁定: 模式有变化则停输出(PWM参数归PWM模式私有) */
        if (pulse_param_get()->mode != g_mode_backup)
        {
          pwm_out_stop();
          acdc_all_off();   /* 切模式必关ACDC */
          main_mode_output_enter();   /* 进CS模式即启动T3时基(ClrEn=OFF时CH1静默) */
        }
        g_ui_state = UI_HOME_BROWSE;
      }
      else if (id == KEY_ID_CONFIRM && ev == KEY_EVENT_LONG)
      {
        /* 取消, 恢复原模式 */
        pulse_param_set_mode(g_mode_backup);
        pwm_out_stop();             /* 清掉预览期间可能已启动的CS时基 */
        main_mode_output_enter();   /* 恢复的模式若是CS则重启时基 */
        main_rebuild_page();
        main_fix_scroll();
        g_ui_state = UI_HOME_BROWSE;
      }
      break;

    case UI_CH_PAGE:
      if (move && id == KEY_ID_UP)
      {
        g_ch_cursor = (g_ch_cursor == 0u)
                      ? (uint8_t)(PULSE_CH_COUNT + 1u) : (uint8_t)(g_ch_cursor - 1u);
        ch_fix_scroll();
      }
      else if (move && id == KEY_ID_DOWN)
      {
        g_ch_cursor = (g_ch_cursor >= PULSE_CH_COUNT + 1u)
                      ? 0u : (uint8_t)(g_ch_cursor + 1u);
        ch_fix_scroll();
      }
      else if (id == KEY_ID_CONFIRM && ev == KEY_EVENT_RELEASE_SHORT)
      {
        if (g_ch_cursor == 0u)
        {
          g_ui_state = UI_HOME_BROWSE;      /* Back行: 返回主页 */
        }
        else if (g_ch_cursor == (uint8_t)(PULSE_CH_COUNT + 1u))
        {
          /* 同步选项: T3主T4从, 勾选后共用一个频率 */
          pulse_sync_toggle();
          main_rebuild_page();      /* 主页频率行数随同步状态变化 */
          main_fix_scroll();
        }
        else
        {
          /* 布尔勾选: 确认直接翻转(映射回通道索引) */
          pulse_ch_toggle((uint8_t)(g_ch_cursor - 1u));
          main_rebuild_page();      /* 主页行数随勾选变化 */
          main_fix_scroll();
        }
      }
      else if (id == KEY_ID_CONFIRM && ev == KEY_EVENT_LONG)
      {
        g_ui_state = UI_HOME_BROWSE;
      }
      break;

    case UI_EDIT_PAGE:
      if (move && (id == KEY_ID_UP || id == KEY_ID_DOWN))
      {
        pulse_edit_step((id == KEY_ID_UP) ? -1 : 1,    /* 上=减 下=加 */
                        edit_step_mult(id));           /* 按住越久步进越大 */
        g_edit_info.value = pulse_edit_value();   /* 同步编辑页显示值 */
      }
      else if (id == KEY_ID_CONFIRM)
      {
        if (ev == KEY_EVENT_RELEASE_SHORT)
        {
          const pulse_param_t *pe = pulse_param_get();

          /* ACDC参数: 无需PWM校验, 提交后若开机即时下发 */
          if (g_edit_row_type == (uint8_t)PULSE_ROW_ACDC_VOL ||
              g_edit_row_type == (uint8_t)PULSE_ROW_ACDC_CUR ||
              g_edit_row_type == (uint8_t)PULSE_ROW_ACDC_PWR ||
              g_edit_row_type == (uint8_t)PULSE_ROW_ACDC_TIMER_START ||
              g_edit_row_type == (uint8_t)PULSE_ROW_ACDC_TIMER_STOP)
          {
            pulse_edit_commit();
            g_ui_state = UI_HOME_BROWSE;
            acdc_apply_current();
          }
          else if (g_edit_row_type == (uint8_t)PULSE_ROW_CS_DA_FREQ ||
                   g_edit_row_type == (uint8_t)PULSE_ROW_CS_DA_DUTY)
          {
            /* DA参数独立校验: 校验通过立即重配TIM2_CH4, 不扰动T3/T4时基 */
            if (pwm_da_validate(pe->cs_da_freq_hz, pe->cs_da_duty_bp))
            {
              pulse_edit_commit();
              g_ui_state = UI_HOME_BROWSE;
              da_out_apply();
            }
            else
            {
              pulse_edit_cancel();
            }
          }
          else if (pe->mode == PULSE_MODE_CLEAR_SINGLE)
          {
            /* CS模式: 独立校验(clear+interval+pulse须装进一个周期) */
            if (pwm_cs_validate(pe->cs_freq_hz, pe->cs_clrw_us,
                                pe->cs_clri_us, pe->cs_pulse_us))
            {
              pulse_edit_commit();    /* 保存返回 */
              g_ui_state = UI_HOME_BROWSE;

              /* CS时基运行中(T3常驻,与ClrEn无关): 停-配-启切到新参数 */
              if (pwm_is_running())
              {
                (void)cs_out_apply();
              }
            }
            else
            {
              pulse_edit_cancel();    /* 拒绝: 值恢复, 输出继续跑旧参数 */
            }
          }
          else
          {
            /* PWM/双脉冲: 方案A, 校验整个PWM配置, 非法则拒绝本次编辑(值回滚) */
            build_pwm_req();          /* 含刚改过的值 */

            if (pwm_validate(&g_pwm_req))
            {
              pulse_edit_commit();    /* 保存返回 */
              g_ui_state = UI_HOME_BROWSE;

              /* 编辑PWM参数不做ACDC安全联动 */

              /* 输出运行中: 停-配-启瞬间切换到新参数 */
              if (pwm_is_running())
              {
                pwm_stop();
                (void)pwm_apply(&g_pwm_req);
              }
            }
            else
            {
              pulse_edit_cancel();    /* 拒绝: 值恢复, 输出继续跑旧参数 */
            }
          }
        }
        else if (ev == KEY_EVENT_LONG)
        {
          pulse_edit_cancel();      /* 取消恢复 */
          g_ui_state = UI_HOME_BROWSE;
        }
      }
      break;

    default:
      g_ui_state = UI_HOME_BROWSE;
      break;
  }

  g_display_dirty = 1;
}

/**
 * @brief  每1秒执行一次的任务: 串口打印 + LED心跳 + 显示刷新标记
 */
static void app_1s_task(void)
{
  const pulse_param_t *p = pulse_param_get();

  g_uptime_s++;

  /* LED0 每2秒翻转一次, 作为心跳指示 */
  if (g_uptime_s % 2 == 0)
  {
    LED0_BLINK();
  }

  snprintf(g_line, sizeof(g_line),
           "Hello, uptime:%lus | Mode=%s PWMEN=%u SYNC=%u TRIG=%lu | T3=%luHz T4=%luHz | "
           "C1[%u] D%u.%02u P%u C2[%u] D%u.%02u P%u C3[%u] D%u.%02u P%u "
           "C4[%u] D%u.%02u P%u C5[%u] D%u.%02u P%u C6[%u] D%u.%02u P%u\r\n",
           (unsigned long)g_uptime_s, pulse_mode_name(p->mode), p->pwm_enabled,
           p->pwm_sync, (unsigned long)pulse_trigger_count(),
           (unsigned long)p->freq_hz[0], (unsigned long)p->freq_hz[1],
           p->ch[0].enabled, p->ch[0].duty_bp / 100u, p->ch[0].duty_bp % 100u, p->ch[0].phase_pct,
           p->ch[1].enabled, p->ch[1].duty_bp / 100u, p->ch[1].duty_bp % 100u, p->ch[1].phase_pct,
           p->ch[2].enabled, p->ch[2].duty_bp / 100u, p->ch[2].duty_bp % 100u, p->ch[2].phase_pct,
           p->ch[3].enabled, p->ch[3].duty_bp / 100u, p->ch[3].duty_bp % 100u, p->ch[3].phase_pct,
           p->ch[4].enabled, p->ch[4].duty_bp / 100u, p->ch[4].duty_bp % 100u, p->ch[4].phase_pct,
           p->ch[5].enabled, p->ch[5].duty_bp / 100u, p->ch[5].duty_bp % 100u, p->ch[5].phase_pct);
  printf("%s", g_line);

  /* ACDC状态(单独一行, 避免主状态行溢出) */
  {
    uint16_t rb_v = 0u;
    uint16_t rb_a = 0u;
    uint16_t rb_kw = 0u;

    can_app_acdc_readback(&rb_v, &rb_a, &rb_kw);
    snprintf(g_line, sizeof(g_line),
             "ACDC:en=%u sw=%u set=%u.%uV/%u.%uA/%u.%uKW "
             "rb=%u.%uV/%u.%uA/%u.%uKW tup=%us tdn=%us\r\n",
             p->acdc_en, p->acdc_on,
             (unsigned)(p->acdc_vol_x10 / 10u), (unsigned)(p->acdc_vol_x10 % 10u),
             (unsigned)(p->acdc_cur_x100 / 100u), (unsigned)(p->acdc_cur_x100 % 100u),
             (unsigned)(p->acdc_pwr_x100 / 100u), (unsigned)(p->acdc_pwr_x100 % 100u),
             (unsigned)(rb_v / 10u), (unsigned)(rb_v % 10u),
             (unsigned)(rb_a / 100u), (unsigned)(rb_a % 100u),
             (unsigned)(rb_kw / 100u), (unsigned)(rb_kw % 100u),
             (unsigned)pulse_start_timer_left(), (unsigned)pulse_stop_timer_left());
    printf("%s", g_line);
  }

  /* CS模式下DA输出状态(独立于ACDC行): 含寄存器实况, 便于排查"无波形" */
  if (p->mode == PULSE_MODE_CLEAR_SINGLE)
  {
    snprintf(g_line, sizeof(g_line),
             "DA:F=%luHz D=%u.%02u%% run=%u CEN=%u CC4E=%u ARR=%lu CCR4=%lu MAPR=%lX\r\n",
             (unsigned long)p->cs_da_freq_hz,
             (unsigned)(p->cs_da_duty_bp / 100u), (unsigned)(p->cs_da_duty_bp % 100u),
             (unsigned)pwm_da_is_running(),
             (unsigned)((TIM2->CR1 & TIM_CR1_CEN) != 0u),
             (unsigned)((TIM2->CCER & TIM_CCER_CC4E) != 0u),
             (unsigned long)TIM2->ARR, (unsigned long)TIM2->CCR4,
             (unsigned long)(AFIO->MAPR & 0x600u));
    printf("%s", g_line);
  }

  /* CAN错误处理(移植自jxps-hipims-basic Running_Error_Handle):
   * 每秒转存通信统计 -> bus-off检查复位 + 发送失败/模块离线检查 + 模块错误位 -> ACDC开机中则自动关机 */
  {
    can_stat_t st;
    can_stat_1s_tick(&st);

    uint8_t boff = can_bus_off_check_reset(&hcan);
    uint8_t comm_err = can_app_error_1s_tick(&st);
    uint32_t mod_err = can_app_acdc_module_errors();

    if (boff != 0u)
    {
      printf(">> CAN bus-off, software reset done (total=%lu)\r\n",
             (unsigned long)can_bus_off_cnt);
    }

    if (((comm_err != CAN_APP_ERR_NONE) || (mod_err != 0u)) && (p->acdc_on != 0u))
    {
      acdc_all_off();
      printf(">> CAN/module error, ACDC auto off (err=%u mod=%08lX)\r\n",
             (unsigned)comm_err, (unsigned long)mod_err);
    }
  }

  /* ACDC心跳: 1Hz(gw协议心跳帧, 开机时另下发过一次关机帧) */
  can_app_1s_task();

  /* ACDC启动倒计时: 归零后执行pending动作 */
  if (pulse_start_timer_tick())
  {
    pulse_pending_t act = pulse_pending_get();

    pulse_pending_clear();
    printf(">> Start timer done, exec pending=%u\r\n", (unsigned)act);
    output_action_exec(act);
  }

  /* ACDC关闭倒计时: 归零后关PWM+ACDC */
  if (pulse_stop_timer_tick())
  {
    pwm_out_stop();
    acdc_all_off();
    printf(">> Stop timer done, PWM+ACDC off\r\n");
  }

  /* 模式行秒数更新, 走整页刷新 */
  g_display_dirty = 1;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_CAN_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  LED1_OFF();
  pulse_param_init();
  printf("param load %s\r\n", pulse_param_load() ? "OK(flash)" : "DEFAULT");
  can_app_init();               /* CAN启动+过滤, 初始化gw电源0x80 */
  key_init();
  display_init();
  pwm_da_stop();                /* TIM2_CH4初始恒低 */
  if (pulse_param_get()->mode == PULSE_MODE_CLEAR_SINGLE)
  {
    /* 上电即CS模式: 与手动切入走同一入口, 启动T3时基+DA。
     * cs_enabled不持久化(上电恒0), 故CH1清零波形仍静默, 使能ClrEn后即可输出;
     * 若此前只开DA不启T3, 则s_cs_clr_on=0 -> pwm_cs_set_clr_output()被忽略, 使能清零无输出 */
    main_mode_output_enter();
  }
  main_rebuild_page();
  printf("pulse-gen started\r\n");

  g_last_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 按键扫描: 处理本轮所有按键事件 */
    key_id_t key_id;
    key_event_t key_ev;

    while ((key_ev = key_scan(&key_id)) != KEY_EVENT_NONE)
    {
      ui_handle_event(key_ev, key_id);
    }

    /* 按需刷新显示(整页约8ms, 不脏不刷) */
    if (g_display_dirty)
    {
      g_display_dirty = 0;

      switch (g_ui_state)
      {
        case UI_HOME_BROWSE:
        case UI_HOME_MODESEL:
          display_show_main_page(&g_page, g_cursor, g_scroll_top,
                                 (g_ui_state == UI_HOME_MODESEL), g_uptime_s);
          break;

        case UI_CH_PAGE:
          display_show_ch_page(pulse_param_get(), g_ch_cursor, g_ch_scroll);
          break;

        case UI_EDIT_PAGE:
          display_show_edit_page(&g_edit_info);
          break;

        default:
          break;
      }
    }

    /* 触发脉冲即时反馈: LED1闪 + 串口打印 */
    {
      static uint32_t s_last_trig = 0;
      uint32_t tc = pulse_trigger_count();

      if (tc != s_last_trig)
      {
        s_last_trig = tc;
        LED1_BLINK();
        printf(">> Trigger #%lu (Mode=%s)\r\n", (unsigned long)tc,
               pulse_mode_name(pulse_param_get()->mode));
      }
    }

    /* 双脉冲序列完成检测(OPM 计满自动停机, 此处收尾) */
    if (pwm_oneshot_poll())
    {
      printf(">> Dual done\r\n");
    }

    /* 清零+单脉冲完成检测(更新中断已卸装, 此处仅打印) */
    if (pwm_cs_poll())
    {
      printf(">> CS pulse done\r\n");
    }

    /* 非阻塞1秒调度 */
    if (HAL_GetTick() - g_last_tick >= 1000)
    {
      g_last_tick += 1000;
      app_1s_task();
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
