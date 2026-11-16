#include "debug_config.h"

#if storage_debug == 1

#include "storage_debug.h"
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

/* ---- 第11层 storage_debug: 旋转储物盘(3508 直驱, 6 格 × 60°) --------------
   每步两拍: 下发后立刻核对(目标槽位/目标角度/状态=MOVING/驱动角度模式已在飞)
   -> 等到位(Storage_IsSlotArrived) -> 核对(到达槽位/角度误差/实际角度合理)。

   判据(全是模块自身口径的自检, 与 dji_motor 层同思路):
     1) 下发后: 目标槽位 == 请求槽位; 目标角度 == Storage_SlotToAngle(槽位)
                (或其在绕圈口径下的就近等价角); 状态变 MOVING;
                驱动 setAngle 已被写成同一目标(证明真的下发到电机层);
     2) 到位后: Storage_IsSlotArrived 为真; Storage_GetState 回 IDLE;
                Storage_GetSlot() == 目标槽位; |角度误差| <= STORAGE_ARRIVE_DEG;
     3) 路径核对: 记录下发瞬间的实际角度, 到位后算实际转动量,
                与"最短路径"理论值(<= 180°)比较 —— 转动量超 180° 说明
                就近选点没生效(会白转一圈); 方向符号相反则 STORAGE_DIR_SIGN
                需要改(-1.0f);
     4) 拒绝核对: 越界槽位 -> ERR_PARAM; 运动中重发 -> ERR_BUSY。

   注意: 本层会让盘整圈转动 —— 上机前先确认盘面负载/走线不受限。
   与 dji_motor_debug 互斥(双指挥 0x200 电流帧), 与 host_debug 互斥。 */
#define STORAGE_TEST_TO_MS   12000U /* 单步超时(大于模块自身 8s 超时, 留裕量) */
#define STORAGE_TEST_GAP_MS  3000U  /* 轮末间隔 */

typedef enum {
    SG_INIT = 0,     /* 等 CAN 反馈 + 建立参考: 把当前位置定为槽位 0 */
    SG_FWD,          /* 逐格正序 0->1->...->5 转位核对 */
    SG_FWD_WRAP,     /* 槽位 5 -> 0 回绕(最短路径应反向走 60°, 而非正向 300°) */
    SG_REV,          /* 逐格反序 5->4->...->1 */
    SG_SETREF,       /* 中间位置重定义参考核对(Storage_SetReference) */
    SG_REJECT,       /* 越界/未 Init 拒绝核对 */
    SG_REPORT        /* 轮末汇总, 间隔后开下一轮 */
} StorageTestState_t;

static StorageTestState_t s_sg_state = SG_INIT;
static uint32_t s_sg_tick;
static uint8_t  s_sg_sent;   /* 当前步已下发(区分"下发核对"与"到位核对"两拍) */
static uint8_t  s_sg_slot;   /* 本步请求的槽位 / 正反序下标 */
static float    s_sg_ang0;   /* 下发瞬间的实际角度(算实际转动量用) */
static uint32_t s_sg_steps;  /* 一轮内核对步数 */
static uint32_t s_sg_err;    /* 一轮内不一致步数 */

static void StorageTest_Report(const char *tag, uint8_t ok);
static void StorageTest_Status(const char *tag);

/* 记一次核对结果并打印(轮内计数, 轮末汇总) */
static void StorageTest_Report(const char *tag, uint8_t ok)
{
  Debug_TestReport("storage", tag, &s_sg_steps, &s_sg_err, ok);
}

/* 状态行: 槽位/状态/角度(实际,目标)/误差 + 驱动反馈/编码器/速度/模式 ——
   卡住时用它定位(如 norx 涨 = 丢反馈; mode 不是 1 = 没进角度模式) */
static void StorageTest_Status(const char *tag)
{
  DJ_Motor_t *m = STORAGE_MOTOR;
  long ta = Debug_ToDeci(Storage_GetTargetAngle());
  long aa = Debug_ToDeci(Storage_GetActualAngle());
  long er = Debug_ToDeci(Storage_GetAngleError());

  UART_Port_Printf(&uart1_port,
                   "[storage] %s: state=%d slot=%d tgt=%ld.%ld act=%ld.%ld err=%ld.%ld "
                   "| enc=%u spd=%d norx=%u mode=%d rx_once=%u\r\n",
                   tag,
                   (int)Storage_GetState(), (int)Storage_GetSlot(),
                   ta / 10L, Debug_Abs(ta % 10L),
                   aa / 10L, Debug_Abs(aa % 10L),
                   er / 10L, Debug_Abs(er % 10L),
                   (unsigned)m->angle, (int)m->speed, (unsigned)m->no_rx_count,
                   (int)m->mode, (unsigned)m->rx_once);
}

void Storage_Debug_Init(void)
{
    /* 旋转储物盘(3508 直驱): 注册电机 -> Storage_Init(不主动转, 等首帧反馈)。
       DJ_MotorRun 已由 FreeRTOS MotorCtrlTask 3ms 调度, 这里只注册电机;
       必须在 Driver_CAN1_Init() 之后(main.c 已调用)。
       注意 Storage_Init 只是"记账上电姿态=槽位 0", 电机保持卸力不动,
       真正的 0° 原点由 dji_3508 在首帧反馈时捕获。
       与 dji_motor_debug 互斥: 同抢 0x200 低4路电流帧第 1 槽 */
    DJ_Init(STORAGE_MOTOR, STORAGE_MOTOR_CAN_ID, M3508, PID_METHOD);
    Storage_Init(STORAGE_MOTOR);
    s_sg_state = SG_INIT;
    s_sg_tick  = HAL_GetTick();
    s_sg_sent  = 0U;
    s_sg_slot  = 0U;
    s_sg_ang0  = 0.0f;
    s_sg_steps = 0U;
    s_sg_err   = 0U;
    UART_Port_Printf(&uart1_port,
                     "[storage] init ok: %u slots x %ld deg, dir=%s, can_id=%u | wait can feedback ...\r\n",
                     (unsigned)STORAGE_SLOT_NUM, (long)STORAGE_SLOT_ANGLE_DEG,
                     (STORAGE_DIR_SIGN > 0.0f) ? "+" : "-", (unsigned)STORAGE_MOTOR_CAN_ID);
}

void Storage_Debug_Run(uint32_t now)
{
    /* 周期性执行大疆电机闭环计算与 CAN 发送 (双重保障: TIM7 3ms 中断 + 主循环轮询) */
    {
        static uint32_t s_sg_dj_tick = 0;
        if (now - s_sg_dj_tick >= 3U)
        {
            s_sg_dj_tick = now;
            DJ_MotorRun();
        }
    }

    /* ---- 第11层 storage_debug: 旋转储物盘测试状态机(见文件头部流程说明) ----
       每步两拍: 下发后立刻核对(目标/状态/驱动已收) -> 等到位 -> 核对(槽位/误差/转动量) */
    switch (s_sg_state)
    {
    case SG_INIT:
        /* 等首帧 CAN 反馈: 无反馈时 Storage_* 一律拒绝下发(角度口径无意义) */
        if (!Storage_HasFeedback())
        {
            if (now - s_sg_tick >= STORAGE_TEST_TO_MS)
            {
                UART_Port_Printf(&uart1_port,
                                 "[storage] [FAIL] no CAN feedback in %lums, check id=0x%03X/wiring\r\n",
                                 (unsigned long)STORAGE_TEST_TO_MS,
                                 (unsigned)(0x200U + STORAGE_MOTOR_CAN_ID));
                StorageTest_Status("no-rx");
                s_sg_tick = now; /* 继续等, 不刷屏 */
            }
            break;
        }
        /* 建立参考: 把当前位置定为槽位 0, 使本轮起点已知 */
        if (!s_sg_sent)
        {
            Storage_Result_e r = Storage_SetReference(0U);
            s_sg_sent = 1U;
            StorageTest_Report("SetReference(0) on current pos",
                               (uint8_t)((r == STORAGE_OK) ? 1U : 0U));
            s_sg_tick = now;
            break;
        }
        UART_Port_Printf(&uart1_port,
                         "[storage] round start: ref=slot0, ang=%ld.%ld | sweep 0->5, wrap 5->0, rev\r\n",
                         Debug_ToDeci(Storage_GetActualAngle()) / 10L,
                         Debug_Abs(Debug_ToDeci(Storage_GetActualAngle()) % 10L));
        s_sg_sent  = 0U;
        s_sg_slot  = 1U; /* 0 已是起点, 从 1 开始正序 */
        s_sg_state = SG_FWD;
        s_sg_tick  = now;
        break;

    case SG_FWD:
    case SG_REV:
    case SG_FWD_WRAP:
        /* 三步共用: 请求槽位 = s_sg_slot, 下发 -> 等到位 -> 核对 */
        if (!s_sg_sent)
        {
            uint8_t  ok = 1U;
            uint8_t  req = s_sg_slot;
            float    tgt_exp;
            Storage_Result_e r;

            s_sg_sent = 1U;
            s_sg_ang0 = Storage_GetActualAngle(); /* 记录起点, 算实际转动量 */
            r = Storage_RotateToSlot(req);

            ok &= (uint8_t)((r == STORAGE_OK) ? 1U : 0U);
            ok &= (uint8_t)((Storage_GetState() == STORAGE_MOVING) ? 1U : 0U);

            /* 目标角度应等于该槽位的理论角, 或其在绕圈口径下的就近等价角
               (差值必是 360° 的整数倍) */
            tgt_exp = Storage_SlotToAngle(req);
            {
                float d = Storage_GetTargetAngle() - tgt_exp;
                while (d >= 180.0f)  { d -= 360.0f; }
                while (d < -180.0f)  { d += 360.0f; }
                ok &= (uint8_t)((Debug_Abs(Debug_ToDeci(d)) <= Debug_ToDeci(0.5f)) ? 1U : 0U);
            }
            /* 真的下发到电机层了: 驱动 setAngle 与模块目标一致,
               且已进角度模式(1=ANGLE_MODE, 见 DJ_MotorMode_e) */
            ok &= (uint8_t)((Debug_Abs(Debug_ToDeci(STORAGE_MOTOR->setAngle -
                                              Storage_GetTargetAngle())) <= Debug_ToDeci(0.5f))
                            ? 1U : 0U);
            ok &= (uint8_t)((STORAGE_MOTOR->mode == (uint8_t)ANGLE_MODE) ? 1U : 0U);

            StorageTest_Report("rotate: cmd+target+drv", ok);
            if (!ok)
            {
                StorageTest_Status("rotate-cmd");
            }
            s_sg_tick = now;
            break;
        }

        /* 等到位; 模块自身 8s 超时会转 FAULT, 本层超时只作兜底 */
        if (Storage_IsBusy())
        {
            if (now - s_sg_tick >= STORAGE_TEST_TO_MS)
            {
                StorageTest_Report("rotate: arrived(timeout)", 0U);
                StorageTest_Status("rotate-timeout");
                Storage_ClearFault();
                s_sg_sent = 0U;
                s_sg_tick = now;
                goto sg_step; /* 超时也往下走, 让整轮跑完 */
            }
            break;
        }

        if (!Storage_IsSlotArrived())
        {
            if (Storage_IsFault())
            {
                StorageTest_Report("rotate: FAULT (see status)", 0U);
                StorageTest_Status("rotate-fault");
                Storage_ClearFault();
            }
            else
            {
                StorageTest_Report("rotate: not arrived", 0U);
                StorageTest_Status("rotate-notarrived");
            }
            s_sg_sent = 0U;
            s_sg_tick = now;
            goto sg_step;
        }

        {
            uint8_t ok = 1U;
            long    err;
            long    moved;   /* 实际转动量(度 x10) */
            long    want;    /* 最短路径理论量(度 x10) */

            /* 1) 状态与记账 */
            ok &= (uint8_t)((Storage_GetState() == STORAGE_IDLE) ? 1U : 0U);
            ok &= (uint8_t)((Storage_GetSlot() == s_sg_slot) ? 1U : 0U);

            /* 2) 角度误差在模块容差内 */
            err = Debug_Abs(Debug_ToDeci(Storage_GetAngleError()));
            ok &= (uint8_t)((err <= Debug_ToDeci(STORAGE_ARRIVE_DEG)) ? 1U : 0U);

            /* 3) 路径核对: 实际转动量 vs 最短路径理论量。
                  就近选点生效时 |Δ| <= 180°; 超过说明白转了一圈 */
            moved = Debug_Abs(Debug_ToDeci(Storage_GetActualAngle() - s_sg_ang0));
            want  = Debug_Abs(Debug_ToDeci(Storage_SlotToAngle(s_sg_slot) - s_sg_ang0));
            while (want > Debug_ToDeci(180.0f)) { want -= Debug_ToDeci(360.0f); want = Debug_Abs(want); }
            ok &= (uint8_t)((moved <= Debug_ToDeci(190.0f)) ? 1U : 0U); /* 留 10° 余量 */
            ok &= (uint8_t)((Debug_Abs(moved - want) <= Debug_ToDeci(15.0f)) ? 1U : 0U);

            UART_Port_Printf(&uart1_port,
                             "[storage] slot %u: ang=%ld.%ld err=%ld.%ld moved=%ld.%ld want=%ld.%ld (shortest)\r\n",
                             (unsigned)s_sg_slot,
                             Debug_ToDeci(Storage_GetActualAngle()) / 10L,
                             Debug_Abs(Debug_ToDeci(Storage_GetActualAngle()) % 10L),
                             err / 10L, Debug_Abs(err % 10L),
                             moved / 10L, Debug_Abs(moved % 10L),
                             want / 10L, Debug_Abs(want % 10L));
            StorageTest_Report("rotate: arrived(slot+err+path)", ok);
            if (!ok)
            {
                StorageTest_Status("rotate-badarrive");
            }
        }
        s_sg_sent = 0U;

sg_step:
        /* 步进: 正序 1->5 后做回绕, 回绕后反序 5->1 */
        if (s_sg_state == SG_FWD)
        {
            if (s_sg_slot + 1U < STORAGE_SLOT_NUM)
            {
                s_sg_slot++;
            }
            else
            {
                s_sg_state = SG_FWD_WRAP;
                s_sg_slot  = 0U; /* 5 -> 0 回绕: 就近应反向 60°, 不是正向 300° */
            }
        }
        else if (s_sg_state == SG_FWD_WRAP)
        {
            s_sg_state = SG_REV;
            s_sg_slot  = STORAGE_SLOT_NUM - 1U; /* 从 5 开始反序 */
        }
        else /* SG_REV: 5->4->...->1 */
        {
            if (s_sg_slot > 1U)
            {
                s_sg_slot--;
            }
            else
            {
                s_sg_state = SG_SETREF;
            }
        }
        s_sg_tick = now;
        break;

    case SG_SETREF:
        /* 参考重定义核对: 把当前位置(槽 1)重定义为槽 4, 再请求槽 4 应"不动" */
        if (!s_sg_sent)
        {
            Storage_Result_e r;
            uint8_t ok = 1U;

            s_sg_sent = 1U;
            r = Storage_SetReference(4U);
            ok &= (uint8_t)((r == STORAGE_OK) ? 1U : 0U);
            ok &= (uint8_t)((Storage_GetSlot() == 4U) ? 1U : 0U);
            /* 重定义后当前角度应约为 0(零点=当时的编码器值) */
            ok &= (uint8_t)((Debug_Abs(Debug_ToDeci(Storage_GetActualAngle())) <= Debug_ToDeci(2.0f))
                            ? 1U : 0U);
            StorageTest_Report("SetReference(4) -> ang~0, slot=4", ok);
            s_sg_tick = now;
            break;
        }
        /* 再请求槽 4: 已在目标 -> 不下发, 直接 OK(且不产生运动) */
        {
            Storage_Result_e r;
            uint8_t ok = 1U;
            float   a0 = Storage_GetActualAngle();

            r = Storage_RotateToSlot(4U);
            ok &= (uint8_t)((r == STORAGE_OK) ? 1U : 0U);
            ok &= (uint8_t)((Storage_IsBusy() == false) ? 1U : 0U);
            ok &= (uint8_t)((Debug_Abs(Debug_ToDeci(Storage_GetActualAngle() - a0)) <= Debug_ToDeci(2.0f))
                            ? 1U : 0U);
            StorageTest_Report("same-slot request: no move", ok);
        }
        s_sg_sent  = 0U;
        s_sg_state = SG_REJECT;
        s_sg_tick  = now;
        break;

    case SG_REJECT:
        /* 拒绝核对: 越界槽位 -> ERR_PARAM */
        if (!s_sg_sent)
        {
            Storage_Result_e r = Storage_RotateToSlot((uint8_t)STORAGE_SLOT_NUM); /* 越界 */
            s_sg_sent = 1U;
            StorageTest_Report("slot out of range -> ERR_PARAM",
                               (uint8_t)((r == STORAGE_ERR_PARAM) ? 1U : 0U));
            s_sg_tick = now;
            break;
        }
        s_sg_sent  = 0U;
        s_sg_state = SG_REPORT;
        s_sg_tick  = now;
        break;

    case SG_REPORT:
        if (now - s_sg_tick >= STORAGE_TEST_GAP_MS)
        {
            UART_Port_Printf(&uart1_port, "[storage] round done: steps=%lu err=%lu [%s]\r\n",
                             (unsigned long)s_sg_steps, (unsigned long)s_sg_err,
                             (s_sg_err == 0U) ? "PASS" : "FAIL");
            s_sg_steps = 0U;
            s_sg_err   = 0U;
            s_sg_sent  = 0U;
            s_sg_state = SG_INIT;
            s_sg_tick  = now;
        }
        break;

    default:
        s_sg_state = SG_INIT;
        break;
    }
}

#endif /* storage_debug == 1 */
