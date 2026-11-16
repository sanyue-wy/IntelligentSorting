#include "debug_config.h"

#if dji_motor_debug == 1 || dji_vofa_debug == 1

#include "dji_3508_debug.h"
#include "dji_3508.h"
#include "drv_can_debug.h"
#include "debug_shared.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

#endif

#if dji_motor_debug == 1
/* ---- 第6层 dji_motor_debug: DJI 3508 1s 转 60 度位置闭环自检 ----
   机构: 3508 经减速比约 19.2 驱动负载(如 6 格储物盘, 每格 60°)。
   测试流程:
     1. 等待 CAN1 0x201 首帧反馈, 捕获当前机械位置为 0.0° 基准原点;
     2. 正向步进: 每 1000ms (1s) 转 +60°, 依次达到 60°->120°->180°->240°->300°->360°;
     3. 360° 顶端保持 1s (检查 6 步累计到位误差与锁死稳定性);
     4. 反向步进: 每 1000ms (1s) 转 -60°, 依次回到 300°->240°->180°->120°->60°->0° (防绞线);
     5. 0° 原点保持 1s, 汇总整轮自检结果, 自动开始下一轮往复循环。
*/
#define DJ_TEST_MOTOR          (&DJ_Motor3508[0]) /* 被测电机实例(默认 1 号电机) */
#define DJ_TEST_ID             1                  /* 电机编号 1~4: 反馈帧 0x201~0x204, 电流走 0x200 低 4 路 */
#define DJ_TEST_STEP_DEG       60.0f              /* 每次旋转角度 (60°) */
#define DJ_TEST_STEP_MS        1000U              /* 单步耗时 1s (1000ms) */
#define DJ_TEST_STEPS_PER_REV  6U                 /* 单向步数: 6 步 x 60° = 360° (对应储物盘 6 格) */
#define DJ_TEST_SPEED_LIMIT    1200.0f            /* 角度环最高限速 (电机侧 r/min, 经 19.2 减速后输出轴约 62.5 rpm, 动作平稳无冲击) */
#define DJ_TEST_ROUND_TRIP     1                  /* 1=正转 360° 后反转回 0° (往复防绞线); 0=单向连续步进 */
#define DJ_TEST_FIREWATER_PLOT 1                  /* 1=适配 VOFA+ FireWater 数据引擎输出 5 通道曲线波形; 0=纯文本日志模式 */

typedef enum {
    DJ_ST_WAIT_FB = 0,  /* 等首帧反馈: 验证通信并确立 0° 起点 */
    DJ_ST_STEP_FWD,     /* 正向步进: 每 1s 转 +60° (6 步成圈 360°) */
    DJ_ST_HOLD_TOP,     /* 360° 顶端保持 1s */
    DJ_ST_STEP_REV,     /* 反向步进: 每 1s 转 -60° (6 步回 0°) */
    DJ_ST_HOLD_ZERO,    /* 0° 原点保持 1s, 汇总轮次并循环 */
} DjiTestState_t;

static DjiTestState_t s_dji_state = DJ_ST_WAIT_FB;
static uint32_t s_dji_tick = 0;
static uint32_t s_dji_track_tick = 0;
static uint8_t  s_dji_step = 0;
static float    s_dji_target_angle = 0.0f;
static uint32_t s_dji_rounds = 0;
static uint32_t s_dj_run_count = 0;

/* CAN ESR 错误寄存器解码(方便串口定位未通电/断线/无终端电阻) */
static inline const char *DJ_DecodeCanEsr(uint32_t esr)
{
    if ((esr & (1U << 2)) != 0U) return "BOFF(Bus-Off! Check 120R & line)";
    if ((esr & (1U << 1)) != 0U) return "EPVF(Error Passive)";
    if ((esr & (1U << 0)) != 0U) return "EWGF(Error Warning)";
    uint8_t lec = (uint8_t)((esr >> 4) & 0x07U);
    switch (lec)
    {
        case 0: return "OK";
        case 1: return "Stuff Err";
        case 2: return "Form Err";
        case 3: return "ACK Err(No ACK! Check 24V power & CAN wire)";
        case 4: return "Bit Recessive Err";
        case 5: return "Bit Dominant Err";
        case 6: return "CRC Err";
        default: return "Other Err";
    }
}

void DJ_Debug_Init(void)
{
    /* 电机编号 1 -> 反馈帧 0x201 订阅 + 电流从 0x200 低 4 路第 1 槽发出 (DJ_MotorRun 统一由 MotorCtrlTask 3ms 调度) */
    DJ_Init(DJ_TEST_MOTOR, DJ_TEST_ID, M3508, PID_METHOD);
    s_dji_state        = DJ_ST_WAIT_FB;
    s_dji_tick         = HAL_GetTick();
    s_dji_track_tick   = s_dji_tick;
    s_dji_step         = 0U;
    s_dji_target_angle = 0.0f;
    s_dji_rounds       = 0U;
    s_dj_run_count     = 0U;
    UART_Port_Printf(&uart1_port,
                     "\r\n======================================================\r\n"
                     "[dji] DJI 3508 1s/60deg Test Started (Bare-Metal DEBUG Mode)\r\n"
                     "[dji] Config: ID=%u | RxID=0x%03X TxID=0x%03X | Step=60deg/1000ms\r\n"
                     "[dji] CAN1 Status: FreeMailbox=%lu, ESR=0x%08lX (%s)\r\n"
                     "======================================================\r\n",
                     DJ_TEST_ID, 0x200U + DJ_TEST_ID, 0x200U,
                     (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(can1_bus.hcan),
                     (unsigned long)can1_bus.hcan->Instance->ESR,
                     DJ_DecodeCanEsr(can1_bus.hcan->Instance->ESR));
}

void DJ_Debug_Run(uint32_t now)
{
    /* 周期性执行大疆电机闭环计算与 CAN 发送 (双重保障: TIM7 3ms 中断 + 主循环轮询) */
    {
        static uint32_t s_dj_ctrl_tick = 0;
        if (now - s_dj_ctrl_tick >= 3U)
        {
            s_dj_ctrl_tick = now;
            s_dj_run_count++;
            DJ_MotorRun();
        }
    }

    switch (s_dji_state)
    {
        case DJ_ST_WAIT_FB:
            /* 首帧反馈到达前电机不上力: 验证 CAN1 接收 0x201 是否正常 */
            if (DJ_TEST_MOTOR->rx_once)
            {
                DJ_ClearAngle(DJ_TEST_MOTOR); /* 将当前物理位置确立为 0.0° 基准原点 */
                s_dji_step         = 1U;
                s_dji_target_angle = DJ_TEST_STEP_DEG;
                DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                s_dji_state = DJ_ST_STEP_FWD;
                s_dji_tick  = now;
                s_dji_track_tick = now;

                long tgt_d = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "\r\n[dji][PASS] CAN feedback 0x%03X received! (enc=%u spd=%d rpm cur=%d mA)\r\n"
                                 "[dji][INFO] Origin established (0.0 deg). Starting 1s/60deg test (6 steps x 60deg = 360deg)\r\n"
                                 "[dji][STEP] >>> FWD Step 1/%u: target=%ld.%ld deg\r\n",
                                 0x200U + DJ_TEST_ID,
                                 (unsigned)DJ_TEST_MOTOR->angle, (int)DJ_TEST_MOTOR->speed, (int)DJ_TEST_MOTOR->current,
                                 (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, Debug_Abs(tgt_d % 10L));
            }
            else if (now - s_dji_tick >= 1000U)
            {
                s_dji_tick = now;
                uint32_t esr = can1_bus.hcan->Instance->ESR;
                /* 每 1s 汇报一次通信状态, 方便排查未接线/未通电/ID不匹配 */
                UART_Port_Printf(&uart1_port,
                                 "[dji][WAIT_FB] Target 0x%03X | CAN rx=%lu tx=%lu err=%lu free=%lu | ESR=0x%08lX (%s) | last_rx=0x%03X\r\n",
                                 0x200U + DJ_TEST_ID,
                                 (unsigned long)can1_bus.stats.rx_count,
                                 (unsigned long)can1_bus.stats.tx_count,
                                 (unsigned long)can1_bus.stats.bus_error,
                                 (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(can1_bus.hcan),
                                 (unsigned long)esr,
                                 DJ_DecodeCanEsr(esr),
                                 s_can_rx.id);

                if (s_can_rx.id >= 0x201 && s_can_rx.id <= 0x208 && s_can_rx.id != (0x200U + DJ_TEST_ID))
                {
                    UART_Port_Printf(&uart1_port,
                                     "[dji][WARN] Motor ID %u (0x%03X) detected on CAN bus! But test is listening for ID %u (0x%03X). Check DIP switch!\r\n",
                                     (unsigned)(s_can_rx.id - 0x200U), s_can_rx.id,
                                     DJ_TEST_ID, 0x200U + DJ_TEST_ID);
                }
            }
            break;

        case DJ_ST_STEP_FWD:
#if (DJ_TEST_FIREWATER_PLOT == 1)
            /* 50ms 周期向 VOFA+ FireWater 引擎输出 5 通道曲线数据: 目标角度,实际角度,实时速度,控制电流,步数 */
            if (now - s_dji_track_tick >= 50U)
            {
                s_dji_track_tick = now;
                long trk_act = Debug_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", Debug_Abs(trk_tgt / 10L), Debug_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", Debug_Abs(trk_act / 10L), Debug_Abs(trk_act % 10L),
                                 (int)DJ_TEST_MOTOR->speed,
                                 (int)DJ_TEST_MOTOR->setCurrent,
                                 (unsigned)s_dji_step);
            }
#else
            /* 纯文本模式: 每 200ms 实时输出闭环状态追踪(方便观察电流和编码器跳动) */
            if (now - s_dji_track_tick >= 200U)
            {
                s_dji_track_tick = now;
                long trk_act = Debug_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = Debug_ToDeci(s_dji_target_angle);
                long trk_err = Debug_ToDeci(DJ_TEST_MOTOR->total_angle - s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "[dji][RUN] FWD %u/%u | tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld) | cur_cmd=%d mA spd=%d enc=%u | norx=%u run_cnt=%lu\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 trk_tgt / 10L, Debug_Abs(trk_tgt % 10L),
                                 trk_act / 10L, Debug_Abs(trk_act % 10L),
                                 (trk_err < 0L) ? "-" : "+", Debug_Abs(trk_err / 10L), Debug_Abs(trk_err % 10L),
                                 (int)DJ_TEST_MOTOR->setCurrent, (int)DJ_TEST_MOTOR->speed,
                                 (unsigned)DJ_TEST_MOTOR->angle,
                                 (unsigned)DJ_TEST_MOTOR->no_rx_count, (unsigned long)s_dj_run_count);
            }
#endif

            /* 正向步进: 每 1s 转 60 度 */
            if (now - s_dji_tick >= DJ_TEST_STEP_MS)
            {
                float act_angle = DJ_TEST_MOTOR->total_angle;
                float err       = act_angle - s_dji_target_angle;
                long tgt_d      = Debug_ToDeci(s_dji_target_angle);
                long act_d      = Debug_ToDeci(act_angle);
                long err_d      = Debug_ToDeci(err);

                UART_Port_Printf(&uart1_port,
                                 "[dji][STEP] <<< FWD Step %u/%u done: tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld deg) spd=%d rpm cur=%d mA\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, Debug_Abs(tgt_d % 10L),
                                 act_d / 10L, Debug_Abs(act_d % 10L),
                                 (err_d < 0L) ? "-" : "+", Debug_Abs(err_d / 10L), Debug_Abs(err_d % 10L),
                                 (int)DJ_TEST_MOTOR->speed, (int)DJ_TEST_MOTOR->current);

                s_dji_step++;
                if (s_dji_step <= DJ_TEST_STEPS_PER_REV)
                {
                    s_dji_target_angle = (float)s_dji_step * DJ_TEST_STEP_DEG;
                    DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                    s_dji_tick = now;

                    long nxt_d = Debug_ToDeci(s_dji_target_angle);
                    UART_Port_Printf(&uart1_port,
                                     "[dji][STEP] >>> FWD Step %u/%u: target=%ld.%ld deg\r\n",
                                     (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                     nxt_d / 10L, Debug_Abs(nxt_d % 10L));
                }
                else
                {
                    /* 6 步完成, 已达到 360° */
#if (DJ_TEST_ROUND_TRIP == 1)
                    s_dji_state = DJ_ST_HOLD_TOP;
                    s_dji_tick  = now;
                    UART_Port_Printf(&uart1_port,
                                     "[dji][INFO] Full circle (360 deg) reached! Hold 1s, then reverse step back to 0 deg...\r\n");
#else
                    /* 连续同向步进 */
                    s_dji_step = 1U;
                    s_dji_target_angle += DJ_TEST_STEP_DEG;
                    DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                    s_dji_tick = now;
                    long nxt_d = Debug_ToDeci(s_dji_target_angle);
                    UART_Port_Printf(&uart1_port,
                                     "[dji][STEP] >>> Continue Step: target=%ld.%ld deg\r\n",
                                     nxt_d / 10L, Debug_Abs(nxt_d % 10L));
#endif
                }
            }
            break;

        case DJ_ST_HOLD_TOP:
#if (DJ_TEST_FIREWATER_PLOT == 1)
            /* 50ms 周期向 VOFA+ FireWater 引擎输出保持状态曲线 */
            if (now - s_dji_track_tick >= 50U)
            {
                s_dji_track_tick = now;
                long trk_act = Debug_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", Debug_Abs(trk_tgt / 10L), Debug_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", Debug_Abs(trk_act / 10L), Debug_Abs(trk_act % 10L),
                                 (int)DJ_TEST_MOTOR->speed,
                                 (int)DJ_TEST_MOTOR->setCurrent,
                                 (unsigned)s_dji_step);
            }
#endif
            /* 在 360° 顶端保持 1s 检查稳定性 */
            if (now - s_dji_tick >= DJ_TEST_STEP_MS)
            {
                s_dji_step         = DJ_TEST_STEPS_PER_REV - 1U; /* 倒序从 5 步(300°)开始 */
                s_dji_target_angle = (float)s_dji_step * DJ_TEST_STEP_DEG;
                DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                s_dji_state = DJ_ST_STEP_REV;
                s_dji_tick  = now;
                s_dji_track_tick = now;

                long tgt_d = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "[dji][STEP] >>> REV Step %u/%u: target=%ld.%ld deg\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, Debug_Abs(tgt_d % 10L));
            }
            break;

        case DJ_ST_STEP_REV:
#if (DJ_TEST_FIREWATER_PLOT == 1)
            /* 50ms 周期向 VOFA+ FireWater 引擎输出 5 通道曲线数据 */
            if (now - s_dji_track_tick >= 50U)
            {
                s_dji_track_tick = now;
                long trk_act = Debug_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", Debug_Abs(trk_tgt / 10L), Debug_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", Debug_Abs(trk_act / 10L), Debug_Abs(trk_act % 10L),
                                 (int)DJ_TEST_MOTOR->speed,
                                 (int)DJ_TEST_MOTOR->setCurrent,
                                 (unsigned)s_dji_step);
            }
#else
            /* 每 200ms 实时输出闭环状态追踪 */
            if (now - s_dji_track_tick >= 200U)
            {
                s_dji_track_tick = now;
                long trk_act = Debug_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = Debug_ToDeci(s_dji_target_angle);
                long trk_err = Debug_ToDeci(DJ_TEST_MOTOR->total_angle - s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "[dji][RUN] REV %u/%u | tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld) | cur_cmd=%d mA spd=%d enc=%u | norx=%u run_cnt=%lu\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 trk_tgt / 10L, Debug_Abs(trk_tgt % 10L),
                                 trk_act / 10L, Debug_Abs(trk_act % 10L),
                                 (trk_err < 0L) ? "-" : "+", Debug_Abs(trk_err / 10L), Debug_Abs(trk_err % 10L),
                                 (int)DJ_TEST_MOTOR->setCurrent, (int)DJ_TEST_MOTOR->speed,
                                 (unsigned)DJ_TEST_MOTOR->angle,
                                 (unsigned)DJ_TEST_MOTOR->no_rx_count, (unsigned long)s_dj_run_count);
            }
#endif

            /* 反向步进回 0°: 每 1s 转 -60° */
            if (now - s_dji_tick >= DJ_TEST_STEP_MS)
            {
                float act_angle = DJ_TEST_MOTOR->total_angle;
                float err       = act_angle - s_dji_target_angle;
                long tgt_d      = Debug_ToDeci(s_dji_target_angle);
                long act_d      = Debug_ToDeci(act_angle);
                long err_d      = Debug_ToDeci(err);

                UART_Port_Printf(&uart1_port,
                                 "[dji][STEP] <<< REV Step %u/%u done: tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld deg) spd=%d rpm cur=%d mA\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, Debug_Abs(tgt_d % 10L),
                                 act_d / 10L, Debug_Abs(act_d % 10L),
                                 (err_d < 0L) ? "-" : "+", Debug_Abs(err_d / 10L), Debug_Abs(err_d % 10L),
                                 (int)DJ_TEST_MOTOR->speed, (int)DJ_TEST_MOTOR->current);

                if (s_dji_step > 0U)
                {
                    s_dji_step--;
                    s_dji_target_angle = (float)s_dji_step * DJ_TEST_STEP_DEG;
                    DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                    s_dji_tick = now;

                    long nxt_d = Debug_ToDeci(s_dji_target_angle);
                    UART_Port_Printf(&uart1_port,
                                     "[dji][STEP] >>> REV Step %u/%u: target=%ld.%ld deg\r\n",
                                     (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                     nxt_d / 10L, Debug_Abs(nxt_d % 10L));
                }
                else
                {
                    /* 回到 0° 原点 */
                    s_dji_state = DJ_ST_HOLD_ZERO;
                    s_dji_tick  = now;
                    UART_Port_Printf(&uart1_port,
                                     "[dji][INFO] Origin (0.0 deg) reached! Hold 1s, round %lu finished.\r\n",
                                     (unsigned long)(++s_dji_rounds));
                }
            }
            break;

        case DJ_ST_HOLD_ZERO:
#if (DJ_TEST_FIREWATER_PLOT == 1)
            /* 50ms 周期向 VOFA+ FireWater 引擎输出回零保持状态曲线 */
            if (now - s_dji_track_tick >= 50U)
            {
                s_dji_track_tick = now;
                long trk_act = Debug_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", Debug_Abs(trk_tgt / 10L), Debug_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", Debug_Abs(trk_act / 10L), Debug_Abs(trk_act % 10L),
                                 (int)DJ_TEST_MOTOR->speed,
                                 (int)DJ_TEST_MOTOR->setCurrent,
                                 (unsigned)s_dji_step);
            }
#endif
            /* 在 0° 原点保持 1s, 然后开启下一轮往复循环 */
            if (now - s_dji_tick >= DJ_TEST_STEP_MS)
            {
                s_dji_step         = 1U;
                s_dji_target_angle = DJ_TEST_STEP_DEG;
                DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                s_dji_state = DJ_ST_STEP_FWD;
                s_dji_tick  = now;
                s_dji_track_tick = now;

                long tgt_d = Debug_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "\r\n[dji][INFO] === Round %lu Start ===\r\n"
                                 "[dji][STEP] >>> FWD Step 1/%u: target=%ld.%ld deg\r\n",
                                 (unsigned long)(s_dji_rounds + 1U),
                                 (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, Debug_Abs(tgt_d % 10L));
            }
            break;

        default:
            s_dji_state = DJ_ST_WAIT_FB;
            break;
    }
}

#endif /* dji_motor_debug == 1 */

