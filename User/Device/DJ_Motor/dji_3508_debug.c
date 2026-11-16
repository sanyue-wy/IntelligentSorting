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
#include "vofa.h"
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

#if dji_vofa_debug == 1
/* ---- 第6.1层 dji_vofa_debug: DJI 3508 VOFA+ PID 在线调参(两分支) ----
   通过 USART1(115200) 对接 VOFA+, 波形一律走 JustFloat 二进制帧
   (6 个小端浮点 + 帧尾 00 00 80 7F), VOFA+ 数据引擎必须选 JustFloat。

   dji_vofa_mode == 1: SPEED 模式, 只调速度环 PID_Speed
     绑定: P1/I1/D1 -> PID_Speed.Kp/Ki/Kd; Spe -> setSpeed(r/min);
           MAX -> PID_Speed.MaxOut(限流 mA); GO!/STP! -> 运行/停机
     波形: 目标转速 / 实际转速 / 电流指令 / 电流反馈 / 母线电压 / 电机温度
     注意: 速度环直接满额输出电流, 电机是自由转动,
           务必先 MAX=1000! 再小 Spe 试探, 调参前卸掉负载。

   dji_vofa_mode == 2: ANGLE 模式, 只调角度环 PID_Angle.pid
     绑定: P2/I2/D2 -> PID_Angle.pid.Kp/Ki/Kd; Ang -> setAngle(deg);
           MAX -> PID_Angle.max_out(限速 r/min, 即角度环输出上限); GO!/STP!
     波形: 目标角度 / 实际角度 / 角度环输出(限速) / 实际转速 / 电流指令 / 角误差
     注意: 角度环内层仍走默认 PID_SpeedOfAngle(未经调参), 高速阶跃可能顶电流;
           建议先 MAX=2000! 再逐步加大角度步长。

   两种模式每次只绑定一个环: 另一侧的命令只更新 vofa.para 暂存, 不会推到电机,
   避免调外环时误改内环增益。停机统一走 GO!/STP!: 目标清零 + 切 SPEED_MODE,
   电流归零, 电机安全停转(见 Debug_VofaRelease)。
*/
#define DJ_VF_TEST_MOTOR       (&DJ_Motor3508[0]) /* 被测电机实例(默认1号电机) */
#define DJ_VF_TEST_ID          1                  /* 电机编号 1~4 */
#define DJ_VF_WAVE_PERIOD_MS   20U                /* 波形帧周期(ms), 50Hz */
#define DJ_VF_STEP_PERIOD_MS   3000U              /* 自动阶跃翻转周期(ms) */
#define DJ_VF_SPEED_MODE      dji_vofa_speed      /* 1=SPEED 只调速度环 / 0=ANGLE 只调角度环 */

/* SPEED 模式的初值与上限: 速度环直接出电流, 默认值保守 */
#define DJ_VF_SPEED_TGT       300.0f             /* Spe 默认目标(r/min) */
#define DJ_VF_SPEED_MAXOUT    1000.0f            /* MAX 默认限流(mA), 先小后大 */
/* ANGLE 模式的初值与上限 */
#define DJ_VF_ANGLE_DEFAULT   0.0f               /* Ang 默认目标(deg) */
#define DJ_VF_ANGLE_MAXOUT    5000.0f            /* MAX 默认限速(r/min) */

/* 自动阶跃(可选, 1=开): 周期发默认阶跃幅值, 不用手点 Ang */
#define DJ_VF_AUTO_STEP       0                  /* ANGLE 模式: 0<->DJ_VF_STEP_DEG 交替 */
#define DJ_VF_AUTO_STEP_SPEED 0                  /* SPEED 模式: 0<->DJ_VF_SPEED_TGT 交替 */
#define DJ_VF_STEP_DEG        360.0f             /* 自动阶跃角度幅值(deg) */

typedef enum {
    DJ_VF_WAIT_FB = 0, /* 等待首帧反馈建立(验证 CAN 通信) */
    DJ_VF_STOP,        /* 收到 STP!: 已停机, 目标清零, 等 GO! 恢复 */
    DJ_VF_RUNNING      /* 闭环就绪, 调参运行中 */
} DjiVofaState_t;

static DjiVofaState_t s_djvf_state = DJ_VF_WAIT_FB;
static uint32_t s_djvf_tick = 0;
static uint32_t s_djvf_wave_tick = 0;
static uint32_t s_djvf_step_tick = 0;
static uint8_t  s_djvf_step_flag = 0;
static uint8_t  s_djvf_report_done = 0U;

/* newlib-nano 未链 _printf_float, %f 打印为空串 —— 所有调参日志走定点整数.
   把浮点放大 100 倍取整(xx.xx), 负数四舍五入而不是直接截断 */
static inline long DJVF_F2x100(float v)
{
    return (long)((v >= 0.0f) ? (v * 100.0f + 0.5f) : (v * 100.0f - 0.5f));
}

/* 停机动作: 目标清零 + 切 SPEED_MODE + 目标转速 0 -> 电流闭环回 0
   必须切 SPEED_MODE, 否则 ANGLE_MODE 下 setAngle 停在旧目标会继续顶电流 */
static void Debug_VofaRelease(void)
{
    DJ_VF_TEST_MOTOR->setSpeed = 0.0f;
    DJ_VF_TEST_MOTOR->setAngle = 0.0f;
    DJ_VF_TEST_MOTOR->mode     = SPEED_MODE;
}

/* 启动动作: 按模式重新下发目标, 并把停机期间积累的积分清掉 */
static void Debug_VofaResume(void)
{
#if DJ_VF_SPEED_MODE==0
    DJ_SetAngle(DJ_VF_TEST_MOTOR, vofa.para.angle_target, DJ_VF_TEST_MOTOR->PID_Angle.max_out);
#else
    DJ_SetSpeed(DJ_VF_TEST_MOTOR, vofa.para.speed_target);
#endif
    /* 停机期间误差持续存在, 积分项会一直涨, 恢复瞬间猛踢 */
    PID_Reset_Integral(&DJ_VF_TEST_MOTOR->PID_Angle.pid);
    PID_Reset_Integral(&DJ_VF_TEST_MOTOR->PID_SpeedOfAngle);
    PID_Reset_Integral(&DJ_VF_TEST_MOTOR->PID_Speed);
}

void DJVofa_Debug_Init(void)
{
    /* 1. 初始化 VOFA+: 接管 USART1 进行波形输出与参数解析 (波特率 115200) */
    Vofa_Init(&vofa, &uart1_port);

    /* 2. 注册并初始化 DJI 3508 电机 (1号电机, PID_METHOD 串级控制;
          DJ_MotorRun 统一由 FreeRTOS MotorCtrlTask 3ms 调度) */
    DJ_Init(DJ_VF_TEST_MOTOR, DJ_VF_TEST_ID, M3508, PID_METHOD);

    /* 3. 绑定 VOFA 调参参数 —— 关键: 一次只绑定一个环(绑定函数内部会解绑另一侧),
          所以速度分支的 P2/I2/D2、角度分支的 P1/I1/D1 都只会写进 vofa.para 暂存,
          不会误改电机上正在跑的另一个环。 */
#if DJ_VF_SPEED_MODE==0
    /* ANGLE 模式(只调位置环): MAX -> PID_Angle.max_out(角度环输出限速 r/min) */
    DJ_VF_TEST_MOTOR->PID_Angle.max_out = DJ_VF_ANGLE_MAXOUT;
    vofa.para.limit = DJ_VF_ANGLE_MAXOUT;
    vofa.para.angle_target = DJ_VF_ANGLE_DEFAULT;
    Vofa_BindPositionPid(&vofa, &DJ_VF_TEST_MOTOR->PID_Angle.pid,
                         &DJ_VF_TEST_MOTOR->setAngle,
                         &DJ_VF_TEST_MOTOR->PID_Angle.max_out);
    UART_Port_Printf(&uart1_port,
                     "[dji_vofa] ANGLE mode(id=%u): P2/I2/D2 + Ang=deg + MAX=r/min, GO!/STP!\r\n"
                     "[dji_vofa] VOFA+ data engine MUST be JustFloat(6ch) @115200\r\n",
                     DJ_VF_TEST_ID);
#else
    /* SPEED 模式(只调速度环): MAX -> PID_Speed.MaxOut(输出限流 mA) */
    DJ_VF_TEST_MOTOR->PID_Speed.MaxOut = DJ_VF_SPEED_MAXOUT;
    vofa.para.limit = DJ_VF_SPEED_MAXOUT;
    vofa.para.speed_target = DJ_VF_SPEED_TGT;
    Vofa_BindSpeedPid(&vofa, &DJ_VF_TEST_MOTOR->PID_Speed,
                      &DJ_VF_TEST_MOTOR->setSpeed,
                      &DJ_VF_TEST_MOTOR->PID_Speed.MaxOut);
    UART_Port_Printf(&uart1_port,
                     "[dji_vofa] SPEED mode(id=%u): P1/I1/D1 + Spe=r/min + MAX=mA, GO!/STP!\r\n"
                     "[dji_vofa] VOFA+ data engine MUST be JustFloat(6ch) @115200\r\n"
                     "[dji_vofa] CAUTION: speed loop drives current directly, unload before tuning\r\n",
                     DJ_VF_TEST_ID);
#endif
    /* 初始增益已由绑定函数从 PID 对象回填到 vofa.para, 这里不重复覆盖 */

    /* 4. 上电默认停机: 电机在收到 GO! 之前不发电流(调参安全默认) */
    vofa.para.run_flag = 0.0f;
    Debug_VofaRelease();

    s_djvf_state = DJ_VF_STOP;
    s_djvf_tick  = HAL_GetTick();
    s_djvf_wave_tick = s_djvf_tick;
    s_djvf_step_tick = s_djvf_tick;
    s_djvf_step_flag = 0U;
    s_djvf_report_done = 0U;
    UART_Port_Printf(&uart1_port,
                     "[dji_vofa] init ok, wait feedback id=0x%03X ... (idle, send GO! to run)\r\n",
                     0x200U + DJ_VF_TEST_ID);
}

void DJVofa_Debug_Run(uint32_t now)
{
    /* ---- 第6.1层 dji_vofa_debug: DJI 3508 VOFA+ PID 在线调参状态机 ----
       DJ_MotorRun 已经在 FreeRTOS MotorCtrlTask 任务中按 3ms 硬实时周期进行
       串级 PID 运算(ANGLE_MODE: 角度环 -> 速度内环 -> 电流; SPEED_MODE: 速度环 -> 电流)。
       debug_run 这里负责:
         1. 等待首帧 CAN 反馈建立, 打一次就绪横幅;
         2. 常态停机, 收到 GO! 才按当前模式重新下发目标并进闭环;
         3. 50Hz (20ms) 周期上报 6 通道浮点波形(JustFloat 二进制帧);
         4. 可选自动阶跃(若开启 DJ_VF_AUTO_STEP / DJ_VF_AUTO_STEP_SPEED)。

       分支差异(dji_vofa_mode):
         =1 SPEED: Spe=目标转速, MAX=限流, 波形=转速/电流四件套
         =2 ANGLE: Ang=目标角度, MAX=限速, 波形=角度/角误差 + 转速/电流
         =0 整层不编译(debug_init/debug_run 里不生成任何调参代码)
       注意 newlib-nano 未链 _printf_float, 所有打印走定点整数, 不用 %f。
    */
    /* 停机/运行切换: run_flag 由 ISR 里的命令解析写(0/1), 单调阈值防止抖动 */
    if (s_djvf_state != DJ_VF_WAIT_FB)
    {
        if ((vofa.para.run_flag >= 0.5f) && s_djvf_state == DJ_VF_STOP)
        {
            Debug_VofaResume();
            s_djvf_state = DJ_VF_RUNNING;
            s_djvf_tick = now;
#if DJ_VF_SPEED_MODE==0
            UART_Port_Printf(&uart1_port,
                             "[dji_vofa] RUN (angle): tgt=%ld.%02ld deg | P2=%ld.%02ld I2=%ld.%02ld D2=%ld.%02ld | MAX=%ld rpm\r\n",
                             (long)vofa.para.angle_target, DJVF_F2x100(vofa.para.angle_target) % 100L,
                             (long)vofa.para.position_kp, DJVF_F2x100(vofa.para.position_kp) % 100L,
                             (long)vofa.para.position_ki, DJVF_F2x100(vofa.para.position_ki) % 100L,
                             (long)vofa.para.position_kd, DJVF_F2x100(vofa.para.position_kd) % 100L,
                             (long)vofa.para.limit);
#else
            UART_Port_Printf(&uart1_port,
                             "[dji_vofa] RUN (speed): tgt=%ld r/min | P1=%ld.%02ld I1=%ld.%02ld D1=%ld.%02ld | MAX=%ld mA\r\n",
                             (long)vofa.para.speed_target,
                             (long)vofa.para.speed_kp, DJVF_F2x100(vofa.para.speed_kp) % 100L,
                             (long)vofa.para.speed_ki, DJVF_F2x100(vofa.para.speed_ki) % 100L,
                             (long)vofa.para.speed_kd, DJVF_F2x100(vofa.para.speed_kd) % 100L,
                             (long)vofa.para.limit);
#endif
        }
        else if ((vofa.para.run_flag < 0.5f) && s_djvf_state == DJ_VF_RUNNING)
        {
            Debug_VofaRelease();
            s_djvf_state = DJ_VF_STOP;
            s_djvf_tick = now;
            UART_Port_Printf(&uart1_port, "[dji_vofa] STOP (target cleared, current zeroed)\r\n");
        }
    }

    switch (s_djvf_state)
    {
        case DJ_VF_WAIT_FB:
            /* 等待首帧反馈到达 (验证 CAN1 接收 0x200+DJ_VF_TEST_ID 正常) */
            if (DJ_VF_TEST_MOTOR->rx_once)
            {
                DJ_ClearAngle(DJ_VF_TEST_MOTOR); /* 上电位姿定为 0deg 参考 */
                s_djvf_state = DJ_VF_STOP;
                s_djvf_tick  = now;
                s_djvf_wave_tick = now;
                s_djvf_report_done = 1U;
                UART_Port_Printf(&uart1_port,
                                 "[dji_vofa] [PASS] fb ok (enc=%u spd=%d), idle=0deg ref.\r\n"
                                 "[dji_vofa] send GO! to run, STP! to stop; see header for cmds.\r\n",
                                 DJ_VF_TEST_MOTOR->angle, (int)DJ_VF_TEST_MOTOR->speed);
            }
            else if (now - s_djvf_tick >= 3000U)
            {
                s_djvf_tick = now;
                UART_Port_Printf(&uart1_port,
                                 "[dji_vofa] [FAIL] no fb in 3s (can_rx=%lu buserr=%lu esr=0x%08lX)\r\n",
                                 (unsigned long)can1_bus.stats.rx_count,
                                 (unsigned long)can1_bus.stats.bus_error,
                                 (unsigned long)can1_bus.hcan->Instance->ESR);
            }
            break;

        case DJ_VF_STOP:
            /* 已停机: 不做自动阶跃, 直接落到底部共用波形段(目标恒 0, 可看停机是否真卸力) */
            break;

        case DJ_VF_RUNNING:
#if DJ_VF_SPEED_MODE==0
#if DJ_VF_AUTO_STEP==1
            /* 自动阶跃: 每 DJ_VF_STEP_PERIOD_MS 在 0deg 与 DJ_VF_STEP_DEG 之间往返 */
            if (now - s_djvf_step_tick >= DJ_VF_STEP_PERIOD_MS)
            {
                s_djvf_step_tick = now;
                s_djvf_step_flag = (uint8_t)(!s_djvf_step_flag);
                float step_angle = s_djvf_step_flag ? DJ_VF_STEP_DEG : 0.0f;
                vofa.para.angle_target = step_angle; /* 同步暂存, 与 setAngle 保持一致 */
            }
#endif
#else
#if DJ_VF_AUTO_STEP_SPEED==1
            /* 自动阶跃: 目标转速在 0 与 DJ_VF_SPEED_TGT 之间往返 */
            if (now - s_djvf_step_tick >= DJ_VF_STEP_PERIOD_MS)
            {
                s_djvf_step_tick = now;
                s_djvf_step_flag = (uint8_t)(!s_djvf_step_flag);
                float step_rpm = s_djvf_step_flag ? DJ_VF_SPEED_TGT : 0.0f;
                vofa.para.speed_target = step_rpm; /* 同步暂存, 与 setSpeed 保持一致 */
            }
#endif
#endif
            break;

        default:
            s_djvf_state = DJ_VF_WAIT_FB;
            break;
    }

    /* 停机态与运行态都发波形(仅等首帧阶段不发): 保证 VOFA+ 数据流连续不断流 */
    if ((s_djvf_state == DJ_VF_RUNNING || s_djvf_state == DJ_VF_STOP) &&
        (now - s_djvf_wave_tick >= DJ_VF_WAVE_PERIOD_MS))
    {
        s_djvf_wave_tick = now;
#if DJ_VF_SPEED_MODE==0
        /* ANGLE 模式 6 通道:
           ch0 目标角度(deg)  ch1 实际角度(deg)  ch2 角度环输出/限速(r/min)
           ch3 实际转速(r/min) ch4 电流指令(mA)   ch5 角误差(deg) */
        float ch[6];
        ch[0] = vofa.para.angle_target;
        ch[1] = DJ_VF_TEST_MOTOR->total_angle;
        ch[2] = DJ_VF_TEST_MOTOR->PID_Angle.out;
        ch[3] = (float)DJ_VF_TEST_MOTOR->speed;
        ch[4] = (float)DJ_VF_TEST_MOTOR->setCurrent;
        ch[5] = vofa.para.angle_target - DJ_VF_TEST_MOTOR->total_angle;
        Vofa_SendFloats(&vofa, ch, 6);
#else
        /* SPEED 模式 6 通道:
           ch0 目标转速(r/min) ch1 实际转速(r/min) ch2 电流指令(mA)
           ch3 电流反馈(mA)     ch4 母线电压(V)     ch5 电机温度(degC) */
        float ch[6];
        ch[0] = vofa.para.speed_target;
        ch[1] = (float)DJ_VF_TEST_MOTOR->speed;
        ch[2] = (float)DJ_VF_TEST_MOTOR->setCurrent;
        ch[3] = (float)DJ_VF_TEST_MOTOR->current;
        ch[4] = (float)DJ_VF_TEST_MOTOR->voltage;
        ch[5] = (float)DJ_VF_TEST_MOTOR->temperature;
        Vofa_SendFloats(&vofa, ch, 6);
#endif
    }
}

#endif /* dji_vofa_debug == 1 */

