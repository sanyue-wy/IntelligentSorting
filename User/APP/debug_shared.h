#ifndef __DEBUG_SHARED_H__
#define __DEBUG_SHARED_H__

#include <stdint.h>
#include "debug_config.h"
#include "drv_uart.h"
#include "tim.h"

/*==============================================================================
 * 共享自检工具(第6/7/8/10/11/12/14 层复用)
 * 原先每层各写一份完全相同的实现, 现合并到一处。用组合守卫保证"各层仍可
 * 单独打开"的既有性质: 未启用层的实现不参与编译, static inline 未引用时
 * 也不会产生 -Wunused-function 告警。
 *============================================================================*/
#if (dji_motor_debug==1) || (storage_debug==1) || (motion_debug==1) || (full_motion_debug==1)
/* newlib-nano 无 float printf: 浮点按比例四舍五入到整数再打印 */
static inline long Debug_ToFixed(float v, float scale)
{
    float s = v * scale;
    return (long)((s >= 0.0f) ? (s + 0.5f) : (s - 0.5f));
}

/* 三种打印口径共用同一套四舍五入: 0.1° / mm->µm / 0.01mm */
static inline long Debug_ToDeci(float v)  { return Debug_ToFixed(v, 10.0f); }
static inline long Debug_ToUm(float v)    { return Debug_ToFixed(v, 1000.0f); }
static inline long Debug_ToCenti(float v) { return Debug_ToFixed(v, 100.0f); }

static inline long Debug_Abs(long v)
{
    return (v < 0L) ? -v : v;
}
#endif

#if (servo_debug==1) || (grip_debug==1) || (tray_debug==1)
#define DEBUG_SERVO_PWM_FREQ_HZ  50U   /* 与 servo.c 的 SERVO_FREQ_HZ 一致 */
#define DEBUG_SERVO_PULSE_TOL_US 20U   /* 回读脉宽与期望值的允许误差(µs) */

/* 回读 TIM1 CHx 当前输出脉宽(µs): CCR 高电平计数 -> 微秒
   周期取 ARR 寄存器(drv_pwm 已按 50Hz 重算) */
static inline uint32_t Debug_ReadPulseUs(uint32_t hw_ch)
{
  uint32_t ticks  = __HAL_TIM_GET_COMPARE(&htim1, hw_ch);
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;

  if (period <= 1U)
  {
    return 0U;
  }
  return (uint32_t)(((uint64_t)ticks * 1000000U) / ((uint64_t)period * DEBUG_SERVO_PWM_FREQ_HZ));
}

/* 角度 -> 期望脉宽(µs), 与 servo.c 的 0~270° 换算同式 */
static inline uint32_t Debug_ExpPulseUs(uint16_t deg)
{
  if (deg > SERVO_ANGLE_270_MAX)
  {
    deg = SERVO_ANGLE_270_MAX;
  }
  return (uint32_t)((int32_t)SERVO_MIN_US +
                    ((int32_t)deg * ((int32_t)SERVO_MAX_US - (int32_t)SERVO_MIN_US)) /
                    SERVO_ANGLE_270_MAX);
}

/* 读回脉宽并与期望值核对: 供 servo/grip/tray 三层共用。
   exp_us/act_us 可为 NULL; 返回 1=在 ±DEBUG_SERVO_PULSE_TOL_US 内。 */
static inline uint8_t Debug_PulseCheck(uint32_t hw_ch, uint16_t deg,
                                       uint32_t *exp_us, uint32_t *act_us)
{
  uint32_t exp  = Debug_ExpPulseUs(deg);
  uint32_t act  = Debug_ReadPulseUs(hw_ch);
  int32_t  diff = (int32_t)act - (int32_t)exp;

  if (diff < 0)
  {
    diff = -diff;
  }
  if (exp_us != 0) { *exp_us = exp; }
  if (act_us != 0) { *act_us = act; }
  return (diff <= (int32_t)DEBUG_SERVO_PULSE_TOL_US) ? 1U : 0U;
}
#endif

#if (grip_debug==1) || (storage_debug==1) || (tray_debug==1)
/* 记一次核对结果并打印(轮内计数由各层自己持有, 轮末汇总) */
static inline void Debug_TestReport(const char *layer, const char *tag,
                             uint32_t *steps, uint32_t *err, uint8_t ok)
{
  (*steps)++;
  if (!ok)
  {
    (*err)++;
  }
  UART_Port_Printf(&uart1_port, "[%s] %s %s | steps=%lu err=%lu\r\n",
                   layer, tag, (ok != 0U) ? "[ok]" : "[FAIL]",
                   (unsigned long)*steps, (unsigned long)*err);
}
#endif

#endif /* __DEBUG_SHARED_H__ */
