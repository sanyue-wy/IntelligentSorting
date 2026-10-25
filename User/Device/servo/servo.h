/**
 * @file    servo.h
 * @brief   舵机控制接口(±135°)
 *          分层: 输出经 drv_pwm 驱动层(PWM_Channel_*), 舵机模块只做角度↔脉宽换算,
 *          不直接操作 HAL; 50Hz 时间基由 drv_pwm 按定时器实际时钟重算
 *          CH1/CH2/CH3 分别映射 PE9 / PE11 / PE13(引脚复用由 CubeMX 配置)
 *
 *          通道分配: CH1/CH2 = 夹爪(Grip), CH3 = 旋转托盘(Tray)
 */

#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
/* ========================================================================== */
/*  通道定义 (设备层抽象, 不依赖特定硬件定时器宏)                             */
/* ========================================================================== */

typedef enum {
    SERVO_CH_1 = 0,             /* 舵机通道 1 (对应 TIM1 CH1 / PE9) */
    SERVO_CH_2 = 1,             /* 舵机通道 2 (对应 TIM1 CH2 / PE11) */
    SERVO_CH_3 = 2,             /* 舵机通道 3 (对应 TIM1 CH3 / PE13) */
    SERVO_CH_MAX
} ServoChannel_e;

/* ========================================================================== */
/*  配置宏                                                                     */
/* ========================================================================== */

#define SERVO_ANGLE_MAX     135 /* ±135° 模式的角度上限(度) */
#define SERVO_ANGLE_180_MAX 180 /* 0~180° 模式的角度上限(度, Z轴升降舵机专用) */
#define SERVO_ANGLE_270_MAX 270 /* 0~270° 模式的角度上限(度, 夹爪开合与托盘专用) */
#define SERVO_MIN_US        500 /* 0° 对应脉宽(µs) */
#define SERVO_CENTER_US    1500 /* 90°(180°舵机) / 135°(270°舵机) 中位脉宽(µs) */
#define SERVO_MAX_US       2500 /* 180°(180°舵机) / 270°(270°舵机) 满位脉宽(µs) */

/* ========================================================================== */
/*  舵机接口                                                                   */
/* ========================================================================== */

/**
  * @brief  启动 CH1/CH2/CH3 的 PWM 输出并恢复中位
  * @note   必须在 MX_TIM1_Init() 之后调用; CH2/CH3 的输出比较配置由本函数运行时补全
  *         幂等: 三路一并初始化, 重复调用直接返回 —— Grip 与 Tray 可各自调用
  *         (CH1/CH2 = 夹爪, CH3 = 托盘, 见各自模块的通道映射宏)
  */
void Servo_Init(void);

/**
  * @brief  ±135° 舵机角度控制
  * @param  channel TIM_CHANNEL_1 / TIM_CHANNEL_2 / TIM_CHANNEL_3
  * @param  angle   角度, -135 ~ +135 度(超限自动钳位)
  * @note   需先 Servo_Init(); 角度为绝对量, 舵机开环无位置反馈
  */
void Servo_SetAngle_135(uint32_t channel, int16_t angle);

/**
  * @brief  0~180° 舵机角度控制 (专用于 Z 轴升降舵机)
  * @param  channel TIM_CHANNEL_1 / TIM_CHANNEL_2 / TIM_CHANNEL_3
  * @param  angle   角度, 0 ~ 180 度(超限自动钳位, 负值钳到 0)
  *                 0°→500µs, 90°→1500µs(中位), 180°→2500µs
  */
void Servo_SetAngle_180(uint32_t channel, int16_t angle);

/**
  * @brief  0~270° 舵机角度控制(同一行程的另一种角度原点约定)
  * @param  channel TIM_CHANNEL_1 / TIM_CHANNEL_2 / TIM_CHANNEL_3
  * @param  angle   角度, 0 ~ 270 度(超限自动钳位, 负值钳到 0)
  *                 0°→500µs, 135°→1500µs(中位), 270°→2500µs
  * @note   需先 Servo_Init(); 角度为绝对量, 舵机开环无位置反馈
  */
void Servo_SetAngle_270(uint32_t channel, int16_t angle);

/**
  * @brief  获取舵机通道对应的底层定时器硬件通道号 (仅供驱动自检/脉宽回读使用)
  */
uint32_t Servo_GetHwChannel(ServoChannel_e ch);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_H__ */
