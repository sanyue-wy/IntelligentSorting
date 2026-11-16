//
// Created by wy on 2026/9/25.
//

#include "debug.h"
#include "main.h"

#include "drv_uart_debug.h"
#include "drv_can_debug.h"
#include "drv_usb_debug.h"
#include "vofa_debug.h"
#include "stepmotor_debug.h"
#include "dji_3508_debug.h"
#include "servo_debug.h"
#include "grip_debug.h"
#include "storage_debug.h"
#include "tray_debug.h"
#include "motion_sys_XY_debug.h"
#include "host_comm_debug.h"
#include "messagecenter_debug.h"
#include "full_motion_debug.h"

void debug_init(void)
{
    /* ---- 公共底层: 所有层都依赖 (基础外设已在 main.c/RTOS 启动前初始化) ---- */
    CAN_Debug_LoopbackInit();
    MotionSys_Debug_Init();
    HostComm_Debug_Init();
    CAN_Debug_Init();
    UART_Debug_Init();
    USB_Debug_Init();
    Vofa_Debug_Init();
    StepMotor_Debug_Init();
    DJ_Debug_Init();
    DJVofa_Debug_Init();
    Servo_Debug_Init();
    Grip_Debug_Init();
    Storage_Debug_Init();
    Tray_Debug_Init();
    MsgCenter_Debug_Init();
    FullMotion_Debug_Init();
}

//死循环内运行的
void debug_run(void)
{
    uint32_t now = HAL_GetTick();

    UART_Debug_Run(now);
    CAN_Debug_Run(now);
    USB_Debug_Run(now);
    Vofa_Debug_Run(now);
    StepMotor_Debug_Run(now);
    DJ_Debug_Run(now);
    DJVofa_Debug_Run(now);
    Servo_Debug_Run(now);
    Tray_Debug_Run(now);
    Storage_Debug_Run(now);
    Grip_Debug_Run(now);
    MotionSys_Debug_Run(now);
    HostComm_Debug_Run(now);
    MsgCenter_Debug_Run(now);
    FullMotion_Debug_Run(now);
}