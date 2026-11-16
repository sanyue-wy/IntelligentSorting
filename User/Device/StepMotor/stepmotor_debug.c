#include "debug_config.h"

#if stepmotor_debug == 1

#include "stepmotor_debug.h"
#include "stepmotor.h"
#include "drv_can_debug.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

#define ZDT_TEST_ADDR  1     /* 被测步进电机地址, 按实际改 */
#define ZDT_MICROSTEP  16    /* 细分值, 按驱动器设置改 */
#define ZDT_TEST_MOTOR (&StepMotor_ZDT[0])  /* 被测电机实例 */
typedef enum {
    ST_IDLE = 0,             /* 等待使能完成 */
    ST_ENABLE_DONE,          /* 已使能, 准备正转 */
    ST_FWD,                  /* 速度模式正转中 */
    ST_STOPPED,              /* 停止中, 准备反转 */
    ST_REV,                  /* 速度模式反转中 */
    ST_POS_F,                /* 位置模式 +360° */
    ST_POS_R,                /* 位置模式 -360° */
    ST_FINISHED              /* 一轮结束, 回到 ST_IDLE 循环 */
} StepTestState_t;
static volatile StepTestState_t s_step_state = ST_IDLE;
static uint32_t s_step_tick = 0;

void StepMotor_Debug_Init(void)
{
    StepMotor_Init(ZDT_TEST_MOTOR, ZDT_TEST_ADDR, SM_TYPE_18DEG, ZDT_MICROSTEP);
    StepMotor_Enable(ZDT_TEST_MOTOR, true);       /* 使能, 等待电机上电就绪 (StepMotor_Run 统一由 MotorCtrlTask 3ms 调度) */
    s_step_state = ST_IDLE;
    s_step_tick  = HAL_GetTick();
    UART_Port_Printf(&uart1_port, "[step] motor %d enable cmd sent\r\n", ZDT_TEST_ADDR);
}

void StepMotor_Debug_Run(uint32_t now)
{
    /* StepMotor_Run 已按 STEP_CTRL_PERIOD(3ms) 订阅到 TIM7 中断节拍
       (debug_init 里注册), 这里只跑测试状态机 */
    switch (s_step_state)
    {
        case ST_IDLE:
            if (now - s_step_tick >= 1000U)
            {
                s_step_state = ST_ENABLE_DONE;
                s_step_tick  = now;
                UART_Port_Printf(&uart1_port, "[step] enabled, start fwd\r\n");
            }
            break;

        case ST_ENABLE_DONE:
            StepMotor_SetSpeed(ZDT_TEST_MOTOR, 10.0f, 50); /* +10 r/min 正转 */
            s_step_state = ST_FWD;
            s_step_tick  = now;
            break;

        case ST_FWD:
            if (now - s_step_tick >= 3000U)
            {
                StepMotor_Stop(ZDT_TEST_MOTOR);
                s_step_state = ST_STOPPED;
                s_step_tick  = now;
                UART_Port_Printf(&uart1_port, "[step] stop, start rev\r\n");
            }
            break;

        case ST_STOPPED:
            if (now - s_step_tick >= 500U)
            {
                StepMotor_SetSpeed(ZDT_TEST_MOTOR, -10.0f, 50); /* -10 r/min 反转 */
                s_step_state = ST_REV;
                s_step_tick  = now;
            }
            break;

        case ST_REV:
            if (now - s_step_tick >= 3000U)
            {
                StepMotor_Stop(ZDT_TEST_MOTOR);
                s_step_state = ST_POS_F;
                s_step_tick  = now;
            }
            break;

        case ST_POS_F:
            StepMotor_SetAngleInc(ZDT_TEST_MOTOR, 360.0f, 200.0f, 50); /* 相对 +360° */
            s_step_state = ST_POS_R;
            s_step_tick  = now;
            UART_Port_Printf(&uart1_port, "[step] pos +360 deg\r\n");
            break;

        case ST_POS_R:
            if (now - s_step_tick >= 3000U)
            {
                StepMotor_SetAngleInc(ZDT_TEST_MOTOR, -360.0f, 200.0f, 50); /* 相对 -360° */
                s_step_state = ST_FINISHED;
                s_step_tick  = now;
                UART_Port_Printf(&uart1_port, "[step] pos -360 deg\r\n");
            }
            break;

        case ST_FINISHED:
            if (now - s_step_tick >= 3000U)
            {
                s_step_state = ST_IDLE;
                s_step_tick  = now;
                UART_Port_Printf(&uart1_port, "[step] round done, next round in 1s\r\n");
            }
            break;

        default:
            s_step_state = ST_IDLE;
            break;
    }
    /* 顺带打印位置反馈与 CAN 收发的电机应答帧 */
    {
        static uint32_t s_last = 0;
        if (now - s_last >= 1000U)
        {
            s_last = now;
            /* total_angle 转成整数度打印: newlib-nano 未开 float printf */
            long deg = (long)(ZDT_TEST_MOTOR->total_angle + (ZDT_TEST_MOTOR->total_angle >= 0.0f ? 0.5f : -0.5f));
            UART_Port_Printf(&uart1_port,
                             "[step] pos=%ld deg (pulse=%ld) | can tx=%lu rx=%lu txerr=%lu free=%lu esr=0x%08lX | last reply: id=0x%03X dlc=%u [%02X %02X %02X %02X]\r\n",
                             deg, (long)ZDT_TEST_MOTOR->curPulse,
                             (unsigned long)can1_bus.stats.tx_count,
                             (unsigned long)can1_bus.stats.rx_count,
                             (unsigned long)can1_bus.stats.tx_error,
                             (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(can1_bus.hcan),
                             (unsigned long)can1_bus.hcan->Instance->ESR,
                             s_can_rx.id, s_can_rx.dlc,
                             s_can_rx.data[0], s_can_rx.data[1], s_can_rx.data[2], s_can_rx.data[3]);
        }
    }
}

#endif /* stepmotor_debug == 1 */
