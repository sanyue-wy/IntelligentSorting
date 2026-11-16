#include "debug_config.h"

#if motion_debug == 1

#include "motion_sys_XY_debug.h"
#include "motion_sys_XY.h"
#include "stepmotor.h"
#include "debug_shared.h"
#include "drv_can_debug.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

/* ---- 第8层 motion_debug: CoreXY 运动系统循环测试 -----------------------
   流程: 每轮起点清零重同步 -> 8 条单腿(4 条轴向验证两电机同/反向 +
   4 条对角线验证 CoreXY 单电机混控) -> 正方形 4 段连发(验证 lookahead
   弯道平滑) -> 汇总 -> 3s 后开下一轮。
   判据: 参考(规划)坐标 vs 期望 <50µm —— 规划层自检;
         实际(闭环反馈)坐标 vs 期望 <1mm —— QPos 流式跟随精度。 */
#define MT_TOL_CMD_UM   50L     /* 规划坐标容差 (µm) */
#define MT_TOL_ACT_UM   1000L   /* 实际坐标容差 (µm) */
#define MT_LEG_FEED     60.0f   /* 单腿速度 mm/s */
#define MT_FAST_FEED    100.0f  /* 连发段速度 mm/s */
#define MT_SETTLE_MS    300U    /* 停稳等待: 转 IDLE 后再等该时长才测 */
#define MT_ROUND_GAP_MS 3000U   /* 每轮间隔 */
#define MT_FAULT_RETRY_MS 5000U /* FAULT 后重试间隔 */

typedef enum
{
  MT_INIT = 0,  /* 每轮起点: SetPosition 清零重同步 */
  MT_LEG,       /* 单腿段: 在飞(刷新时间戳)->停稳->检查->发下一条 */
  MT_SQUARE,    /* 正方形 4 段连发: 同上 */
  MT_DONE,      /* 本轮完成, 打汇总, 间隔后循环 */
  MT_FAULT,     /* 入队失败/通信故障: 已 Stop 善后, 延时后重试 */
} MotionTestState_t;

typedef struct
{
  float       dx, dy; /* 相对位移 (mm) */
  float       feed;   /* 速度 (mm/s) */
  const char *tag;    /* 打印标签 */
} MTLeg_t;

static const MTLeg_t s_mt_legs[] = {
    { 20.0f,   0.0f, MT_LEG_FEED, "X+ 20mm (两电机同向)" },
    {-20.0f,   0.0f, MT_LEG_FEED, "X- 20mm 回原点" },
    {  0.0f,  20.0f, MT_LEG_FEED, "Y+ 20mm (两电机反向)" },
    {  0.0f, -20.0f, MT_LEG_FEED, "Y- 20mm 回原点" },
    { 15.0f,  15.0f, MT_LEG_FEED, "对角 +X+Y (仅A电机转)" },
    {-15.0f, -15.0f, MT_LEG_FEED, "对角回原点 (仅A电机转)" },
    { 15.0f, -15.0f, MT_LEG_FEED, "对角 +X-Y (仅B电机转)" },
    {-15.0f,  15.0f, MT_LEG_FEED, "对角回原点 (仅B电机转)" },
};
#define MT_LEG_CNT ((uint8_t)(sizeof(s_mt_legs) / sizeof(s_mt_legs[0])))

static MotionTestState_t s_mt_state = MT_INIT;
static uint8_t  s_mt_idx;          /* 当前腿下标 */
static uint32_t s_mt_tick;         /* 状态时间戳(在飞时每拍刷新) */
static uint32_t s_mt_last_print;   /* 1s 状态行节拍 */
static float    s_mt_exp_x, s_mt_exp_y; /* 期望坐标 = 最后下发目标 */
static uint32_t s_mt_pass, s_mt_fail;

static void   MotionTest_Check(const char *tag);
static void   MotionTest_Fail(const char *why);

/**
  * @brief  到位检查: 参考(规划)坐标严判 50µm(规划层数学自检),
  *         实际(闭环反馈)坐标判 1mm(QPos 流式跟随精度)
  */
static void MotionTest_Check(const char *tag)
{
    float cx, cy, ax, ay;
    long dcx, dcy, dax, day;
    uint8_t ok;

    MotionSys_XY_GetCmdPos(&cx, &cy);
    MotionSys_XY_GetActualPos(&ax, &ay);
    dcx = Debug_Abs(Debug_ToUm(cx - s_mt_exp_x));
    dcy = Debug_Abs(Debug_ToUm(cy - s_mt_exp_y));
    dax = Debug_Abs(Debug_ToUm(ax - s_mt_exp_x));
    day = Debug_Abs(Debug_ToUm(ay - s_mt_exp_y));
    ok = (dcx <= MT_TOL_CMD_UM && dcy <= MT_TOL_CMD_UM &&
          dax <= MT_TOL_ACT_UM && day <= MT_TOL_ACT_UM) ? 1U : 0U;

    if (ok)
    {
        s_mt_pass++;
    }
    else
    {
        s_mt_fail++;
    }
    UART_Port_Printf(&uart1_port,
                     "[motion] [%s] %s | exp=(%ld,%ld) cmd_err=(%ld,%ld) act_err=(%ld,%ld)um\r\n",
                     ok ? "PASS" : "FAIL", tag,
                     Debug_ToUm(s_mt_exp_x), Debug_ToUm(s_mt_exp_y),
                     dcx, dcy, dax, day);
}

/* 入队/状态失败: 记一次 FAIL, Stop 善后, 转 FAULT 重试 */
static void MotionTest_Fail(const char *why)
{
    s_mt_fail++;
    UART_Port_Printf(&uart1_port, "[motion] [FAIL] %s -> Stop\r\n", why);
    MotionSys_XY_Stop();
    s_mt_state = MT_FAULT;
    s_mt_tick = HAL_GetTick();
}

void MotionSys_Debug_Init(void)
{
    /* CoreXY 运动系统(仿 Voron/Klipper): 注册 A/B 电机 -> QPos 参数 -> 清零建原点。
       运动插补(1ms MotionSys_XY_Tick)与步进轮询(3ms StepMotor_Run)由 FreeRTOS MotorCtrlTask 统一调度 */
    MotionSys_XY_Init();
    UART_Port_Printf(&uart1_port, "[motion] corexy init ok, test loop: 8 legs + square\r\n");
}

void MotionSys_Debug_Run(uint32_t now)
{
    /* ---- 第8层 motion_debug: CoreXY 循环测试状态机(见文件头部流程说明) ---- */
    {
        MotionSys_XY_State_e mst = MotionSys_XY_GetState();

        /* 通信故障: 只在进入 FAULT 时打印并善后一次(Stop 在主循环上下文发) */
        if (mst == MS_XY_FAULT && s_mt_state != MT_FAULT)
        {
            UART_Port_Printf(&uart1_port, "[motion] [FAIL] comm FAULT -> Stop\r\n");
            MotionSys_XY_Stop();
            s_mt_fail++;
            s_mt_state = MT_FAULT;
            s_mt_tick = now;
        }

        switch (s_mt_state)
        {
        case MT_INIT:
            /* 每轮起点: 参考/实际清零重同步, 消除上一轮累计误差 */
            if (now - s_mt_tick >= 1000U)
            {
                /* 每轮重发 QPos 参数(运动模式=01 绝对): 上电那一次若丢失/被拒,
                   FC 会按相对模式累加跑飞; 应答状态由下方 F1 打印核对 */
                Emm_V5_Set_QPos_Params(MS_XY_MOTOR_A_ADDR, MS_XY_QPOS_VEL_RPM,
                                       MS_XY_QPOS_ACC, 1U, false);
                Emm_V5_Set_QPos_Params(MS_XY_MOTOR_B_ADDR, MS_XY_QPOS_VEL_RPM,
                                       MS_XY_QPOS_ACC, 1U, false);

                if (MotionSys_XY_SetPosition(0.0f, 0.0f) != MS_XY_OK)
                {
                    MotionTest_Fail("SetPosition busy");
                    break;
                }
                s_mt_exp_x = 0.0f;
                s_mt_exp_y = 0.0f;
                s_mt_idx = 0U;
                if (MotionSys_XY_MoveRel(s_mt_legs[0].dx, s_mt_legs[0].dy,
                                         s_mt_legs[0].feed) != MS_XY_OK)
                {
                    MotionTest_Fail("leg0 enqueue");
                    break;
                }
                s_mt_exp_x += s_mt_legs[0].dx;
                s_mt_exp_y += s_mt_legs[0].dy;
                s_mt_tick = now;
                s_mt_state = MT_LEG;
                UART_Port_Printf(&uart1_port, "[motion] -- round start, leg 1/8 %s\r\n",
                                 s_mt_legs[0].tag);
            }
            break;

        case MT_LEG:
            if (MotionSys_XY_IsBusy())
            {
                s_mt_tick = now; /* 在飞: 持续刷新, 停稳计时从 IDLE 后起算 */
                break;
            }
            if (now - s_mt_tick < MT_SETTLE_MS)
            {
                break; /* 等驱动器停稳再测, 避开跟随滞后 */
            }
            MotionTest_Check(s_mt_legs[s_mt_idx].tag);
            s_mt_idx++;
            if (s_mt_idx < MT_LEG_CNT)
            {
                if (MotionSys_XY_MoveRel(s_mt_legs[s_mt_idx].dx, s_mt_legs[s_mt_idx].dy,
                                         s_mt_legs[s_mt_idx].feed) != MS_XY_OK)
                {
                    MotionTest_Fail("leg enqueue");
                    break;
                }
                s_mt_exp_x += s_mt_legs[s_mt_idx].dx;
                s_mt_exp_y += s_mt_legs[s_mt_idx].dy;
                s_mt_tick = now;
                UART_Port_Printf(&uart1_port, "[motion] -- leg %u/8 %s\r\n",
                                 (unsigned)(s_mt_idx + 1U), s_mt_legs[s_mt_idx].tag);
            }
            else
            {
                /* 正方形 4 段一口气连发: 4 条全部入队后一次规划,
                   验证 lookahead 在 90° 弯角不停车(期望回到原点 0,0) */
                if (MotionSys_XY_MoveTo(25.0f,  0.0f, MT_FAST_FEED) != MS_XY_OK ||
                    MotionSys_XY_MoveTo(25.0f, 25.0f, MT_FAST_FEED) != MS_XY_OK ||
                    MotionSys_XY_MoveTo( 0.0f, 25.0f, MT_FAST_FEED) != MS_XY_OK ||
                    MotionSys_XY_MoveTo( 0.0f,  0.0f, MT_FAST_FEED) != MS_XY_OK)
                {
                    MotionTest_Fail("square enqueue");
                    break;
                }
                s_mt_tick = now;
                s_mt_state = MT_SQUARE;
                UART_Port_Printf(&uart1_port,
                                 "[motion] -- square 4-seg burst, feed %ld um/s\r\n",
                                 (long)(MT_FAST_FEED * 1000.0f));
            }
            break;

        case MT_SQUARE:
            if (MotionSys_XY_IsBusy())
            {
                s_mt_tick = now;
                break;
            }
            if (now - s_mt_tick < MT_SETTLE_MS)
            {
                break;
            }
            MotionTest_Check("square 4-seg burst (lookahead)");
            UART_Port_Printf(&uart1_port,
                             "[motion] round done: pass=%lu fail=%lu, next round in %ums\r\n",
                             (unsigned long)s_mt_pass, (unsigned long)s_mt_fail,
                             (unsigned)MT_ROUND_GAP_MS);
            s_mt_state = MT_DONE;
            s_mt_tick = now;
            break;

        case MT_DONE:
            if (now - s_mt_tick >= MT_ROUND_GAP_MS)
            {
                s_mt_tick = now;
                s_mt_state = MT_INIT;
            }
            break;

        case MT_FAULT:
            /* Stop 已在进入时发过; 5s 后回到 INIT 整轮重试 */
            if (now - s_mt_tick >= MT_FAULT_RETRY_MS)
            {
                s_mt_tick = now;
                s_mt_state = MT_INIT;
            }
            break;

        default:
            s_mt_state = MT_INIT;
            break;
        }

        /* F1 应答状态(每次重发后打一行): 02=生效 E2=参数被拒 EE=格式错
           12/22/9F=异步完成类 —— 打 hex 供人工判读 */
        {
            static uint32_t s_f1_seen[2] = {0U, 0U};

            for (uint8_t mi = 0U; mi < 2U; mi++)
            {
                uint32_t n = StepMotor_ZDT[mi].f1_count;

                if (n != s_f1_seen[mi])
                {
                    s_f1_seen[mi] = n;
                    UART_Port_Printf(&uart1_port,
                                     "[motion] F1 reply %c st=%02X n=%lu\r\n",
                                     (mi == 0U) ? 'A' : 'B',
                                     (unsigned)StepMotor_ZDT[mi].f1_status,
                                     (unsigned long)n);
                }
            }
        }

        /* 0x36 原始回包抓点: 首帧或 DLC 变化时打一行 hex —— 核对实际
           回包格式(手册 X42S V1.0.5 §5.5.13 应为 DLC=7 [36 符号 pos4 6B])。
           ISR 写、主循环读, 先在短临界区里整体快照再判断/打印, 防跨帧撕裂 */
        {
            static uint8_t s_raw_seen[2] = {0U, 0U};
            static uint8_t s_raw_dlc[2]  = {0U, 0U};

            for (uint8_t mi = 0U; mi < 2U; mi++)
            {
                uint8_t  dlc;
                uint32_t cnt;
                uint8_t  buf[8];
                uint32_t primask;

                cnt = StepMotor_ZDT[mi].cpos_raw_count; /* 单字读, 原子 */
                if (cnt == 0U)
                {
                    continue;
                }

                primask = __get_PRIMASK();
                __disable_irq();
                dlc = StepMotor_ZDT[mi].cpos_raw_dlc;
                for (uint8_t b = 0U; b < 8U; b++)
                {
                    buf[b] = StepMotor_ZDT[mi].cpos_raw_data[b];
                }
                __set_PRIMASK(primask);

                if (s_raw_seen[mi] == 0U || s_raw_dlc[mi] != dlc)
                {
                    s_raw_seen[mi] = 1U;
                    s_raw_dlc[mi]  = dlc;
                    UART_Port_Printf(&uart1_port,
                                     "[motion] CPOS raw %c dlc=%u [%02X %02X %02X %02X %02X %02X %02X %02X] n=%lu\r\n",
                                     (mi == 0U) ? 'A' : 'B',
                                     (unsigned)dlc,
                                     buf[0], buf[1], buf[2], buf[3],
                                     buf[4], buf[5], buf[6], buf[7],
                                     (unsigned long)cnt);
                }
            }
        }

        /* 1s 状态行: 状态/期望/参考/实际/原始反馈/统计 */
        if (now - s_mt_last_print >= 1000U)
        {
            float cx, cy, ax, ay;

            s_mt_last_print = now;
            MotionSys_XY_GetCmdPos(&cx, &cy);
            MotionSys_XY_GetActualPos(&ax, &ay);
            UART_Port_Printf(&uart1_port,
                             "[motion] st=%d busy=%d exp=(%ld,%ld) cmd=(%ld,%ld) act=(%ld,%ld)um raw=(%ld,%ld) P=%lu F=%lu\r\n",
                             (int)mst, (int)MotionSys_XY_IsBusy(),
                             Debug_ToUm(s_mt_exp_x), Debug_ToUm(s_mt_exp_y),
                             Debug_ToUm(cx), Debug_ToUm(cy),
                             Debug_ToUm(ax), Debug_ToUm(ay),
                             (long)StepMotor_ZDT[0].curPulse,
                             (long)StepMotor_ZDT[1].curPulse,
                             (unsigned long)s_mt_pass, (unsigned long)s_mt_fail);
        }
    }
}

#endif /* motion_debug == 1 */
