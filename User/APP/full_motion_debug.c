#include "debug_config.h"

#if full_motion_debug == 1

#include "full_motion_debug.h"
#include "motion_sys_XY.h"
#include "stepmotor.h"
#include "grip.h"
#include "tray.h"
#include "storage.h"
#include "dji_3508.h"
#include "debug_shared.h"
#include "drv_can_debug.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

/* ---- 第14层 full_motion_debug: 全程运动检测状态机 -------------------------
   流程:
     1. FMT_INIT: 等待 3508 反馈建立 + 建立槽位 0 原点 + 重发步进绝对参数 +
        重设 XY (0,0) + 机构安全归位 (Z升/爪开/托盘回0)
     2. FMT_TRAY_ROTATE: 托盘转动 (0° -> 90°)
     3. FMT_XY_TO_MAX: XY 从 (0, 0) 移动到最大位置 (MS_XY_X_MAX, MS_XY_Y_MAX)
     4. FMT_Z_DOWN_1: Z 轴下降到最大 (GRIP_Z_DOWN_DEG)
     5. FMT_JAW_OPEN_1: 打开夹爪 (Grip_Open)
     6. FMT_JAW_CLOSE_1: 夹爪闭合 (Grip_Close 100%)
     7. FMT_Z_UP_1: Z 轴上升 (Grip_ZUp)
     8. FMT_XY_TO_ORIGIN: XY 回到原点 (0, 0)
     9. FMT_STORAGE_ROTATE: 储物盒转动 (切下一个槽位 0~5)
     10. FMT_Z_DOWN_2: Z 轴下降到最大 (GRIP_Z_DOWN_DEG)
     11. FMT_JAW_OPEN_2: 打开夹爪 (Grip_Open)
     12. FMT_JAW_CLOSE_2: 夹爪闭合 (Grip_Close 100%)
     13. FMT_Z_UP_2: Z 轴上升 (Grip_ZUp)
     14. FMT_REPORT: 轮末汇总 + 托盘复位 (回到 0°), 延时后进入下一轮
     15. FMT_FAULT: 故障状态: 停止运动, 延时后重试
*/
typedef enum {
    FMT_INIT = 0,
    FMT_TRAY_ROTATE,
    FMT_XY_TO_MAX,
    FMT_Z_DOWN_1,
    FMT_JAW_OPEN_1,
    FMT_JAW_CLOSE_1,
    FMT_Z_UP_1,
    FMT_XY_TO_ORIGIN,
    FMT_STORAGE_ROTATE,
    FMT_Z_DOWN_2,
    FMT_JAW_OPEN_2,
    FMT_JAW_CLOSE_2,
    FMT_Z_UP_2,
    FMT_REPORT,
    FMT_FAULT
} FullMotionTestState_t;

#define FMT_XY_FEED_MM_S      80.0f   /* XY 运动速度 mm/s */
#define FMT_SETTLE_MS         200U    /* 舵机到位后停稳延时 ms */
#define FMT_XY_SETTLE_MS      300U    /* XY 到位后停稳延时 ms */
#define FMT_TIMEOUT_MS        12000U  /* 单步超时时间 ms */
#define FMT_ROUND_GAP_MS      2500U   /* 轮次间隔 ms */
#define FMT_FAULT_RETRY_MS    5000U   /* 故障恢复间隔 ms */

static FullMotionTestState_t s_fmt_state = FMT_INIT;
static uint32_t s_fmt_tick;
static uint8_t  s_fmt_sent;
static uint8_t  s_fmt_ref_set = 0U;   /* 储物盒基准是否已建立(仅首轮建立) */
static uint8_t  s_fmt_slot    = 0U;   /* 储物盒当前目标槽位 */
static uint32_t s_fmt_round   = 0U;   /* 完成轮次计数 */
static uint32_t s_fmt_pass    = 0U;   /* 通过步骤统计 */
static uint32_t s_fmt_fail    = 0U;   /* 失败步骤统计 */

void FullMotion_Debug_Init(void)
{
    /* 全程运动自检: 闭环步进(CoreXY) + 夹爪双舵机 + 旋转托盘 + 旋转储物盘(3508) */
    MotionSys_XY_Init();
    Grip_Init();
    Grip_Close(100U); /* 初始闭合夹爪, 避免移动过程中碰撞 */
    Tray_Init();
    DJ_Init(STORAGE_MOTOR, STORAGE_MOTOR_CAN_ID, M3508, PID_METHOD);
    Storage_Init(STORAGE_MOTOR);

    s_fmt_state   = FMT_INIT;
    s_fmt_tick    = HAL_GetTick();
    s_fmt_sent    = 0U;
    s_fmt_ref_set = 0U;
    s_fmt_slot    = 0U;
    s_fmt_round   = 0U;
    s_fmt_pass    = 0U;
    s_fmt_fail    = 0U;

    UART_Port_Printf(&uart1_port,
                     "[full_motion] init ok: CoreXY(max=%ld.%01ld,%ld.%01ld) + Grip + Tray + Storage | ready\r\n",
                     (long)MS_XY_X_MAX, (long)(Debug_Abs(Debug_ToCenti(MS_XY_X_MAX) % 100L) / 10L),
                     (long)MS_XY_Y_MAX, (long)(Debug_Abs(Debug_ToCenti(MS_XY_Y_MAX) % 100L) / 10L));
}

void FullMotion_Debug_Run(uint32_t now)
{
    /* ---- 第14层 full_motion_debug: 全程运动检测状态机 ---- */
    {
        MotionSys_XY_State_e mst = MotionSys_XY_GetState();

        /* XY 轴通信故障保护 */
        if (mst == MS_XY_FAULT && s_fmt_state != FMT_FAULT)
        {
            UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] XY comm FAULT -> Stop\r\n");
            MotionSys_XY_Stop();
            s_fmt_fail++;
            s_fmt_state = FMT_FAULT;
            s_fmt_tick  = now;
        }

        switch (s_fmt_state)
        {
        case FMT_INIT:
            /* 等待 3508 电机反馈建立 */
            if (!Storage_HasFeedback())
            {
                if (now - s_fmt_tick >= 3000U)
                {
                    UART_Port_Printf(&uart1_port,
                        "[full_motion] waiting CAN feedback for storage motor 3508...\r\n");
                    s_fmt_tick = now;
                }
                break;
            }

            if (!s_fmt_sent)
            {
                /* 1. 首轮建立 3508 储物盘当前位置为槽位 0 */
                if (!s_fmt_ref_set)
                {
                    Storage_SetReference(0U);
                    s_fmt_ref_set = 1U;
                }

                /* 2. 重发步进绝对模式参数, 避免上电帧丢失导致相对累加跑飞 */
                Emm_V5_Set_QPos_Params(MS_XY_MOTOR_A_ADDR, MS_XY_QPOS_VEL_RPM,
                                       MS_XY_QPOS_ACC, 1U, false);
                Emm_V5_Set_QPos_Params(MS_XY_MOTOR_B_ADDR, MS_XY_QPOS_VEL_RPM,
                                       MS_XY_QPOS_ACC, 1U, false);

                /* 3. 建立 XY 当前位置为原点 (0, 0) */
                MotionSys_XY_SetPosition(0.0f, 0.0f);

                /* 4. 舵机机构上电安全姿态: Z 轴升起, 夹爪闭合(防移动碰撞), 托盘回 0 */
                Grip_ZUp();
                Grip_Close(100U);
                Tray_RotateTo(0U);

                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port,
                    "\r\n[full_motion] ====== Start Round %lu ======\r\n",
                    (unsigned long)(s_fmt_round + 1U));
                break;
            }

            /* 等待机构初始化动作执行完毕并停稳 */
            if (Grip_IsBusy() || Tray_IsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }

            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_TRAY_ROTATE;
            break;

        case FMT_TRAY_ROTATE:
            /* 步骤 1: 托盘转动 (0° -> 90°) */
            if (!s_fmt_sent)
            {
                Tray_RotateTo(90U);
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 1/12: Tray rotating to 90 deg...\r\n");
                break;
            }
            if (Tray_IsBusy())
            {
                if (now - s_fmt_tick >= FMT_TIMEOUT_MS)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 1/12: Tray rotate timeout!\r\n");
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                }
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 1/12: Tray arrived at 90 deg\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_XY_TO_MAX;
            break;

        case FMT_XY_TO_MAX:
            /* 步骤 2: XY 从 (0, 0) 移动到运动最大位置 */
            if (!s_fmt_sent)
            {
                if (MotionSys_XY_MoveTo(MS_XY_X_MAX, MS_XY_Y_MAX, FMT_XY_FEED_MM_S) != MS_XY_OK)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 2/12: MoveTo max pos enqueue failed!\r\n");
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                    break;
                }
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port,
                    "[full_motion] Step 2/12: XY moving from (0,0) to max (%ld.%01ld, %ld.%01ld) mm...\r\n",
                    (long)MS_XY_X_MAX, (long)(Debug_Abs(Debug_ToCenti(MS_XY_X_MAX) % 100L) / 10L),
                    (long)MS_XY_Y_MAX, (long)(Debug_Abs(Debug_ToCenti(MS_XY_Y_MAX) % 100L) / 10L));
                break;
            }
            if (MotionSys_XY_IsBusy())
            {
                if (now - s_fmt_tick >= FMT_TIMEOUT_MS)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 2/12: XY move timeout!\r\n");
                    MotionSys_XY_Stop();
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                }
                break;
            }
            if (now - s_fmt_tick < FMT_XY_SETTLE_MS)
            {
                break;
            }
            {
                float act_x = 0.0f, act_y = 0.0f;
                MotionSys_XY_GetActualPos(&act_x, &act_y);
                long cx = Debug_ToCenti(act_x);
                long cy = Debug_ToCenti(act_y);
                UART_Port_Printf(&uart1_port,
                    "[full_motion] [PASS] Step 2/12: XY arrived at max, act=(%ld.%02ld, %ld.%02ld) mm\r\n",
                    cx / 100L, Debug_Abs(cx % 100L),
                    cy / 100L, Debug_Abs(cy % 100L));
            }
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_Z_DOWN_1;
            break;

        case FMT_Z_DOWN_1:
            /* 步骤 3: Z 轴下降到最大 (180°) */
            if (!s_fmt_sent)
            {
                Grip_ZDown();
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 3/12: Z axis lowering to max (180 deg)...\r\n");
                break;
            }
            if (Grip_ZIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 3/12: Z axis at bottom (180 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_JAW_OPEN_1;
            break;

        case FMT_JAW_OPEN_1:
            /* 步骤 4: 打开夹爪 (270°) */
            if (!s_fmt_sent)
            {
                Grip_Open();
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 4/12: Opening jaw (270 deg)...\r\n");
                break;
            }
            if (Grip_JawIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 4/12: Jaw opened (270 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_JAW_CLOSE_1;
            break;

        case FMT_JAW_CLOSE_1:
            /* 步骤 5: 夹爪闭合 (0°) */
            if (!s_fmt_sent)
            {
                Grip_Close(100U);
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 5/12: Closing jaw (0 deg)...\r\n");
                break;
            }
            if (Grip_JawIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 5/12: Jaw closed (0 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_Z_UP_1;
            break;

        case FMT_Z_UP_1:
            /* 步骤 6: Z 轴上升 (0° 安全位) */
            if (!s_fmt_sent)
            {
                Grip_ZUp();
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 6/12: Z axis rising to safe pos (0 deg)...\r\n");
                break;
            }
            if (Grip_ZIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 6/12: Z axis at top (0 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_XY_TO_ORIGIN;
            break;

        case FMT_XY_TO_ORIGIN:
            /* 步骤 7: 回到原点 (0, 0) */
            if (!s_fmt_sent)
            {
                if (MotionSys_XY_MoveTo(0.0f, 0.0f, FMT_XY_FEED_MM_S) != MS_XY_OK)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 7/12: MoveTo origin failed!\r\n");
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                    break;
                }
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 7/12: XY returning to origin (0, 0)...\r\n");
                break;
            }
            if (MotionSys_XY_IsBusy())
            {
                if (now - s_fmt_tick >= FMT_TIMEOUT_MS)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 7/12: XY return timeout!\r\n");
                    MotionSys_XY_Stop();
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                }
                break;
            }
            if (now - s_fmt_tick < FMT_XY_SETTLE_MS)
            {
                break;
            }
            {
                float act_x = 0.0f, act_y = 0.0f;
                MotionSys_XY_GetActualPos(&act_x, &act_y);
                long cx = Debug_ToCenti(act_x);
                long cy = Debug_ToCenti(act_y);
                UART_Port_Printf(&uart1_port,
                    "[full_motion] [PASS] Step 7/12: XY at origin, act=(%ld.%02ld, %ld.%02ld) mm\r\n",
                    cx / 100L, Debug_Abs(cx % 100L),
                    cy / 100L, Debug_Abs(cy % 100L));
            }
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_STORAGE_ROTATE;
            break;

        case FMT_STORAGE_ROTATE:
            /* 步骤 8: 储物盒转动 (切下一个槽位 0~5) */
            if (!s_fmt_sent)
            {
                s_fmt_slot = (uint8_t)((s_fmt_slot + 1U) % STORAGE_SLOT_NUM);
                if (Storage_RotateToSlot(s_fmt_slot) != STORAGE_OK)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 8/12: Storage rotate call failed!\r\n");
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                    break;
                }
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                {
                    float tgt = Storage_GetTargetAngle();
                    long dt = Debug_ToCenti(tgt);
                    UART_Port_Printf(&uart1_port,
                        "[full_motion] Step 8/12: Storage rotating to slot %u (target %ld.%02ld deg)...\r\n",
                        (unsigned)s_fmt_slot, dt / 100L, Debug_Abs(dt % 100L));
                }
                break;
            }
            if (Storage_IsBusy())
            {
                if (now - s_fmt_tick >= FMT_TIMEOUT_MS)
                {
                    UART_Port_Printf(&uart1_port, "[full_motion] [FAIL] Step 8/12: Storage rotate timeout!\r\n");
                    Storage_ClearFault();
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                }
                break;
            }
            if (!Storage_IsSlotArrived())
            {
                if (now - s_fmt_tick >= 1000U)
                {
                    UART_Port_Printf(&uart1_port,
                        "[full_motion] [FAIL] Step 8/12: Storage slot not arrived, fault=%u\r\n",
                        (unsigned)Storage_IsFault());
                    Storage_ClearFault();
                    s_fmt_fail++;
                    s_fmt_state = FMT_FAULT;
                    s_fmt_tick  = now;
                }
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            {
                float act_ang = Storage_GetActualAngle();
                long da = Debug_ToCenti(act_ang);
                UART_Port_Printf(&uart1_port,
                    "[full_motion] [PASS] Step 8/12: Storage at slot %u, angle=%ld.%02ld deg\r\n",
                    (unsigned)s_fmt_slot, da / 100L, Debug_Abs(da % 100L));
            }
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_Z_DOWN_2;
            break;

        case FMT_Z_DOWN_2:
            /* 步骤 9: Z 轴下降到最大 (180°) */
            if (!s_fmt_sent)
            {
                Grip_ZDown();
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 9/12: Z axis lowering to max (180 deg)...\r\n");
                break;
            }
            if (Grip_ZIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 9/12: Z axis at bottom (180 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_JAW_OPEN_2;
            break;

        case FMT_JAW_OPEN_2:
            /* 步骤 10: 打开夹爪 (270°) */
            if (!s_fmt_sent)
            {
                Grip_Open();
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 10/12: Opening jaw (270 deg)...\r\n");
                break;
            }
            if (Grip_JawIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 10/12: Jaw opened (270 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_JAW_CLOSE_2;
            break;

        case FMT_JAW_CLOSE_2:
            /* 步骤 11: 夹爪闭合 (0°) */
            if (!s_fmt_sent)
            {
                Grip_Close(100U);
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 11/12: Closing jaw (0 deg)...\r\n");
                break;
            }
            if (Grip_JawIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 11/12: Jaw closed (0 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_Z_UP_2;
            break;

        case FMT_Z_UP_2:
            /* 步骤 12: 上升 (0° 安全位) */
            if (!s_fmt_sent)
            {
                Grip_ZUp();
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                UART_Port_Printf(&uart1_port, "[full_motion] Step 12/12: Z axis rising to safe pos (0 deg)...\r\n");
                break;
            }
            if (Grip_ZIsBusy())
            {
                break;
            }
            if (now - s_fmt_tick < FMT_SETTLE_MS)
            {
                break;
            }
            UART_Port_Printf(&uart1_port, "[full_motion] [PASS] Step 12/12: Z axis at top (0 deg)\r\n");
            s_fmt_pass++;
            s_fmt_sent  = 0U;
            s_fmt_tick  = now;
            s_fmt_state = FMT_REPORT;
            break;

        case FMT_REPORT:
            /* 轮末汇总: 托盘复位(回到 0°), 打印通过统计, 等待后进入下一轮 */
            if (!s_fmt_sent)
            {
                Tray_RotateTo(0U);
                s_fmt_round++;
                UART_Port_Printf(&uart1_port,
                    "[full_motion] ====== Round %lu Complete: pass=%lu fail=%lu, next in %ums ======\r\n",
                    (unsigned long)s_fmt_round, (unsigned long)s_fmt_pass, (unsigned long)s_fmt_fail,
                    (unsigned)FMT_ROUND_GAP_MS);
                s_fmt_sent = 1U;
                s_fmt_tick = now;
                break;
            }
            if (Tray_IsBusy())
            {
                break;
            }
            if (now - s_fmt_tick >= FMT_ROUND_GAP_MS)
            {
                s_fmt_sent  = 0U;
                s_fmt_tick  = now;
                s_fmt_state = FMT_INIT;
            }
            break;

        case FMT_FAULT:
            /* 故障恢复: 延时后尝试清故障并重启轮次 */
            if (now - s_fmt_tick >= FMT_FAULT_RETRY_MS)
            {
                UART_Port_Printf(&uart1_port, "[full_motion] Attempting recovery from FAULT...\r\n");
                Storage_ClearFault();
                s_fmt_sent  = 0U;
                s_fmt_tick  = now;
                s_fmt_state = FMT_INIT;
            }
            break;

        default:
            s_fmt_state = FMT_INIT;
            break;
        }
    }
}

#endif /* full_motion_debug == 1 */
