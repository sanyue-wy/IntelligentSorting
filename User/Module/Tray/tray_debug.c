#include "debug_config.h"

#if tray_debug == 1

#include "tray_debug.h"
#include "tray.h"
#include "servo.h"
#include "debug_shared.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

/* ---- 第12层 tray_debug: 旋转托盘(单舵机, 仅旋转) --------------------------
   每步两拍: 下发后立刻核对(回报角度 / CH3 CCR 回读脉宽 / 忙碌标志置起)
   -> 等动作时长走完 -> 到位核对(角度 + 脉宽 + 状态回 IDLE)。

   判据: 期望角度、模块回报角度、回读脉宽(±容差)三者一致, 且忙碌标志
   动作中置起、到位后自动落下 -> 轮末汇总 [PASS]/[FAIL]。
   托盘是开环舵机, 没有位置反馈, 回读 PWM 比较值是唯一能独立验证"输出
   真的变了"的手段(与 servo_debug/grip_debug 同思路)。

   注意: 本层会让托盘整程转动, 先确认托盘上无遮挡/走线不受限。
   与 servo_debug 部分重叠(都驱动 TIM1 通道), 本层只用 CH3。 */
#define TRAY_TEST_TO_MS    3000U  /* 单步超时(动作时长估算留足富余) */
#define TRAY_TEST_GAP_MS   2000U  /* 轮末间隔 */

typedef enum {
    TT_INIT = 0,   /* 等上电姿态(home)走完, 开一轮 */
    TT_SWEEP,      /* 0~270° 逐点扫描 */
    TT_CLAMP,      /* 越界钳位 + 相对转动非法参数核对(不产生新动作) */
    TT_REL,        /* 相对转动核对(含越界钳位) */
    TT_REPORT      /* 轮末汇总, 间隔后开下一轮 */
} TrayTestState_t;

typedef struct {
    int16_t     delta;  /* 相对转动量(度) */
    uint16_t    expect; /* 期望落到该角度 */
    const char *tag;    /* 打印标签 */
} TT_Rel_t;

static const uint16_t s_tt_angles[] = {0U, 45U, 90U, 135U, 180U, 225U, 270U};
#define TT_ANGLE_CNT ((uint8_t)(sizeof(s_tt_angles) / sizeof(s_tt_angles[0])))

static const TT_Rel_t s_tt_rels[] = {
    {-90,   180U, "rel -90 (270->180)"},
    {-1000,   0U, "rel -1000 clamp -> 0"},
    {  45,   45U, "rel +45 (0->45)"},
};
#define TT_REL_CNT ((uint8_t)(sizeof(s_tt_rels) / sizeof(s_tt_rels[0])))

static TrayTestState_t s_tt_state = TT_INIT;
static uint32_t s_tt_tick;
static uint8_t  s_tt_sent;  /* 当前步已下发(区分"下发核对"与"到位核对"两拍) */
static uint8_t  s_tt_idx;   /* 扫描点 / 相对步 下标 */
static uint32_t s_tt_steps; /* 一轮内核对步数 */
static uint32_t s_tt_err;   /* 一轮内不一致步数 */

static uint8_t  Debug_TrayPulseOk(const char *tag, uint16_t deg);
static void     TrayTest_Report(const char *tag, uint8_t ok);

/**
  * @brief  核对 CH3 回读脉宽与期望角度是否一致(不一致当场打 [FAIL] 明细)
  * @retval 1 一致(±DEBUG_SERVO_PULSE_TOL_US); 0 不一致
  */
static uint8_t Debug_TrayPulseOk(const char *tag, uint16_t deg)
{
  uint32_t exp  = Debug_ExpPulseUs(deg);
  uint32_t act  = Debug_ReadPulseUs(Servo_GetHwChannel((ServoChannel_e)TRAY_SERVO_CH));
  int32_t  diff = (int32_t)act - (int32_t)exp;
  uint8_t  ok;

  if (diff < 0)
  {
    diff = -diff;
  }
  ok = (diff <= (int32_t)DEBUG_SERVO_PULSE_TOL_US) ? 1U : 0U;
  if (!ok)
  {
    UART_Port_Printf(&uart1_port,
                     "[tray] [FAIL] %s: deg=%u exp=%ldus act=%ldus\r\n",
                     tag, (unsigned)deg, (long)exp, (long)act);
  }
  return ok;
}

/* 记一次核对结果并打印(轮内计数, 轮末汇总) */
static void TrayTest_Report(const char *tag, uint8_t ok)
{
  Debug_TestReport("tray", tag, &s_tt_steps, &s_tt_err, ok);
}

void Tray_Debug_Init(void)
{
    /* 旋转托盘(单舵机 CH3): Tray_Init 内含 Servo_Init + 上电姿态(home),
       debug_init 在 MX_TIM1_Init 之后调用, 时序满足。
       Servo_Init 幂等, 与 Grip 谁先调都安全 */
    Tray_Init();
    s_tt_state = TT_INIT;
    s_tt_tick  = HAL_GetTick();
    s_tt_sent  = 0U;
    s_tt_idx   = 0U;
    s_tt_steps = 0U;
    s_tt_err   = 0U;
    UART_Port_Printf(&uart1_port,
                     "[tray] init ok: ch%u home=%u deg, range %u~%u | test: sweep 0~270 + rel + clamp\r\n",
                     (unsigned)(TRAY_SERVO_CH + 1U), (unsigned)TRAY_HOME_DEG,
                     (unsigned)TRAY_MIN_DEG, (unsigned)TRAY_MAX_DEG);
}

void Tray_Debug_Run(uint32_t now)
{
    /* ---- 第12层 tray_debug: 旋转托盘测试状态机(见文件头部流程说明) ----
       每步两拍: 下发后立刻核对(角度/脉宽/忙碌) -> 等到位 -> 核对(角度/脉宽/状态) */
    switch (s_tt_state)
    {
    case TT_INIT:
        if (!s_tt_sent)
        {
            s_tt_sent = 1U;
            (void)Tray_Home(); /* 每轮起点摆回已知姿态(不走动时瞬时可继续) */
            s_tt_tick = now;
            break;
        }
        if (Tray_IsBusy() && ((now - s_tt_tick) < TRAY_TEST_TO_MS))
        {
            break; /* 等上电/回零姿态走完 */
        }
        UART_Port_Printf(&uart1_port,
                         "[tray] round start: home=%u deg, sweep %u points, then rel + clamp\r\n",
                         (unsigned)TRAY_HOME_DEG, (unsigned)TT_ANGLE_CNT);
        s_tt_sent  = 0U;
        s_tt_idx   = 0U;
        s_tt_state = TT_SWEEP;
        s_tt_tick  = now;
        break;

    case TT_SWEEP:
    {
        uint16_t deg     = s_tt_angles[s_tt_idx];
        uint8_t  proceed = 0U;

        if (!s_tt_sent)
        {
            uint8_t ok = 1U;
            s_tt_sent = 1U;
            ok &= (uint8_t)((Tray_RotateTo(deg) == TRAY_OK) ? 1U : 0U);
            ok &= (uint8_t)((Tray_GetAngle() == deg) ? 1U : 0U);
            ok &= Debug_TrayPulseOk("sweep cmd", deg);
            TrayTest_Report("sweep cmd: angle+pulse", ok);
            s_tt_tick = now;
            break;
        }
        if (Tray_IsBusy())
        {
            if ((now - s_tt_tick) >= TRAY_TEST_TO_MS) /* 时长估算偏差过大 / 舵机没动 */
            {
                TrayTest_Report("sweep settle(timeout)", 0U);
                proceed = 1U;
            }
        }
        else /* 零长动作(目标与当前相同)会立刻到位 */
        {
            TrayTest_Report("sweep settled: pulse+state",
                            (uint8_t)(Debug_TrayPulseOk("sweep settled", deg) &
                                      (uint8_t)((Tray_GetState() == TRAY_IDLE) ? 1U : 0U)));
            proceed = 1U;
        }
        if (!proceed)
        {
            break;
        }

        s_tt_sent = 0U;
        s_tt_idx++;
        if (s_tt_idx >= TT_ANGLE_CNT)
        {
            s_tt_state = TT_CLAMP;
            s_tt_idx   = 0U;
        }
        s_tt_tick = now;
        break;
    }

    case TT_CLAMP:
        /* 纯核对: 上一段停在 270°, 这几个请求的目标都不变, 不产生新动作 */
        {
            uint8_t ok = 1U;
            ok &= (uint8_t)((Tray_RotateTo(400U) == TRAY_OK) ? 1U : 0U);  /* 越上限 -> 钳到 270 */
            ok &= (uint8_t)((Tray_GetAngle() == TRAY_MAX_DEG) ? 1U : 0U);
            ok &= Debug_TrayPulseOk("clamp hi", TRAY_MAX_DEG);
            ok &= (uint8_t)((Tray_RotateRel(1000) == TRAY_OK) ? 1U : 0U); /* 相对越界 -> 仍钳在 270 */
            ok &= (uint8_t)((Tray_GetAngle() == TRAY_MAX_DEG) ? 1U : 0U);
            ok &= (uint8_t)((Tray_RotateRel(0) == TRAY_ERR_PARAM) ? 1U : 0U); /* delta=0 -> 拒绝 */
            TrayTest_Report("clamp: to(400)->270, rel(+1000)->270, rel(0)->ERR_PARAM", ok);
        }
        s_tt_sent  = 0U;
        s_tt_idx   = 0U;
        s_tt_state = TT_REL;
        s_tt_tick  = now;
        break;

    case TT_REL:
    {
        int16_t  delta   = s_tt_rels[s_tt_idx].delta;
        uint16_t expect  = s_tt_rels[s_tt_idx].expect;
        uint8_t  proceed = 0U;

        if (!s_tt_sent)
        {
            uint8_t ok = 1U;
            s_tt_sent = 1U;
            ok &= (uint8_t)((Tray_RotateRel(delta) == TRAY_OK) ? 1U : 0U);
            ok &= (uint8_t)((Tray_GetAngle() == expect) ? 1U : 0U);
            ok &= Debug_TrayPulseOk(s_tt_rels[s_tt_idx].tag, expect);
            TrayTest_Report("rel cmd: angle+pulse", ok);
            s_tt_tick = now;
            break;
        }
        if (Tray_IsBusy())
        {
            if ((now - s_tt_tick) >= TRAY_TEST_TO_MS)
            {
                TrayTest_Report("rel settle(timeout)", 0U);
                proceed = 1U;
            }
        }
        else
        {
            TrayTest_Report("rel settled: pulse+state",
                            (uint8_t)(Debug_TrayPulseOk(s_tt_rels[s_tt_idx].tag, expect) &
                                      (uint8_t)((Tray_GetState() == TRAY_IDLE) ? 1U : 0U)));
            proceed = 1U;
        }
        if (!proceed)
        {
            break;
        }

        s_tt_sent = 0U;
        s_tt_idx++;
        if (s_tt_idx >= TT_REL_CNT)
        {
            s_tt_state = TT_REPORT;
            s_tt_idx   = 0U;
        }
        s_tt_tick = now;
        break;
    }

    case TT_REPORT:
        if ((now - s_tt_tick) >= TRAY_TEST_GAP_MS)
        {
            UART_Port_Printf(&uart1_port, "[tray] round done: steps=%lu err=%lu [%s]\r\n",
                             (unsigned long)s_tt_steps, (unsigned long)s_tt_err,
                             (s_tt_err == 0U) ? "PASS" : "FAIL");
            s_tt_steps = 0U;
            s_tt_err   = 0U;
            s_tt_sent  = 0U;
            s_tt_idx   = 0U;
            s_tt_state = TT_INIT;
            s_tt_tick  = now;
        }
        break;

    default:
        s_tt_state = TT_INIT;
        break;
    }
}

#endif /* tray_debug == 1 */
