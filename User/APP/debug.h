//
// Created by wy on 2026/9/25.
//

#ifndef __DEBUG_H__
#define __DEBUG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "debug_config.h"

/* 公共打印通道(USART1)与公共总线(CAN1): 各层检测都依赖它们 */
#include "drv_uart.h"
#include "drv_can.h"
#include "tim.h"

#if vofa_debug==1
#include "vofa.h"
#endif

#if stepmotor_debug==1
#include "stepmotor.h"
#endif

#if usb_debug==1
#include "drv_usb.h"
#endif

#if dji_motor_debug==1
#include "dji_3508.h"
#endif

#if dji_vofa_debug==1
#include "dji_3508.h"
#include "vofa.h"
#endif

#if servo_debug==1
#include "servo.h"
#endif

#if grip_debug==1
#include "grip.h"           /* Grip_*: 夹爪双舵机(Z 轴升降 + 开合) */
#include "servo.h"          /* SERVO_MIN_US/MAX_US/ANGLE_270_MAX: 脉宽核对算式 */
#endif

#if storage_debug==1
#include "storage.h"        /* Storage_*: 旋转储物盘(3508 直驱) */
#include "dji_3508.h"       /* DJ_Motor3508 / DJ_Motor_t: 直读反馈核对 */
#endif

#if tray_debug==1
#include "tray.h"           /* Tray_*: 旋转托盘(单舵机, 仅旋转) */
#include "servo.h"          /* SERVO_MIN_US/MAX_US/ANGLE_270_MAX: 脉宽核对算式 */
#endif

#if motion_debug==1
#include "motion_sys_XY.h"
#include "stepmotor.h"     /* 0x36 原始回包诊断打印需要 StepMotor_ZDT */
#endif

#if host_debug==1
#include "host_comm.h"
#include "drv_usb.h"        /* USB_Transmit_Data / usb0: 主机联调测试发帧 */
#include "motion_sys_XY.h"  /* 状态行打印运动态/位置(cmd/act) */
#include "stepmotor.h"      /* StepMotor_ZDT: F1(QPos 参数)应答打印 */
#endif

#if msgcenter_debug==1
#include "messagecenter.h"
#endif

#if full_motion_debug==1
#include "motion_sys_XY.h"  /* CoreXY 运动系统 */
#include "stepmotor.h"      /* 步进电机 QPos 参数重发 */
#include "grip.h"           /* 夹爪双舵机 (Z轴升降 + 开合) */
#include "tray.h"           /* 旋转托盘 (单舵机 CH3) */
#include "storage.h"        /* 旋转储物盒 (DJI 3508) */
#include "dji_3508.h"       /* DJI 电机驱动初始化 */
#endif

void debug_init(void);
void debug_run(void);

#ifdef __cplusplus
}
#endif

#endif /* __DEBUG_H__ */
