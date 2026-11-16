#include "debug_config.h"

#if host_debug == 1

#include "host_comm_debug.h"
#include "host_comm.h"
#include "drv_usb.h"
#include "motion_sys_XY.h"
#include "stepmotor.h"
#include "main.h"
#include "drv_uart.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "task_it.h"
#include "tim.h"
#include <string.h>

/* ---- 第9层 host_debug: 上位机通讯 + 主机联调测试 -----------------------
   HostComm_Poll 排空命令队列执行并上报; 本测试模拟"上位机": 上电后按
   新协议组下行帧, 经 USB CDC 发出(本机回环), 验证完整闭环:
     发帧 -> OnRx 中断组帧/校验/入队/ACK -> Poll 分发执行(XY 会动!) ->
     0x81 事件上报(状态/位置变化 + TASK_DONE_EVENT)。
   每轮序列(TASK_ID 低字节=轮次, 逐轮+1):
     ① 清报警(复位)  ② 运动到 (40,0)  ③ 夹爪闭合  ④ 运动到 (0,40)
     ⑤ 夹爪张开      —— 设备应自动判定任务成功, 补发 TASK_DONE_EVENT
     ⑥ 返回段 (0,0)  ⑦ 3s 间隔后下一轮
   HT_AUTO_TEST: 1=上电自动跑本测试; 0=纯被动模式(等 PC 串口助手发帧),
   两者只能一个在发 —— 双"上位机"会互相清报警/抢 USB 导致无运动 */
#define HT_AUTO_TEST      0
#define HT_WAIT_MS        1500U /* 每步等待(留足运动+夹爪时间) */
#define HT_ROUND_GAP_MS   3000U /* 每轮间隔 */
#define HT_TEST_TASK_ID   0xA0000001U /* 轮次叠加进低字节 */

typedef enum
{
  HT_OFF = 0, /* 纯被动: 等 PC 串口助手发帧(手动联调) */
  HT_INIT,    /* 等首帧上报确认链路可用(USB 枚举完成) */
  HT_STEP,    /* 发送一步指令, 等待 HT_WAIT_MS */
  HT_GAP      /* 本轮结束, 间隔后开下一轮 */
} HostTestState_t;

#if (HT_AUTO_TEST == 1)
static uint8_t ht_frame[HOST_FRAME_LEN]; /* 静态缓冲(须活到 CDC 发完) */
static HostTestState_t s_ht_state = HT_INIT;
static uint8_t  s_ht_step;               /* 当前步下标 */
static uint32_t s_ht_tick;
static uint32_t s_ht_round;              /* 轮次(也做 TASK_ID 低字节) */
static uint16_t s_ht_seq;                /* 下行 SEQ(单调递增) */
#endif

#if host_debug==1 && HT_AUTO_TEST==1
static void HostTest_Send(uint8_t flags, int32_t x_um, int32_t y_um,
                          uint8_t grip_cmd, const char *tag);
#endif

/* 首次运动诊断行(两种模式共用): CAN 邮箱/ESR + A/B 电机 F1(QPos)应答状态 */
static void HostComm_PrintDiag(void)
{
  static uint8_t s_printed;
  HostDiag_t d;

  if (s_printed)
  {
    return;
  }
  HostComm_GetDiag(&d);
  if (!d.done)
  {
    return; /* 还没收到过运动命令 */
  }
  s_printed = 1U;
  UART_Port_Printf(&uart1_port,
                   "[host] diag free=%u esr=0x%08lX | A f1=%02X n=%lu norx=%u | B f1=%02X n=%lu norx=%u\r\n",
                   (unsigned)d.free_mb, (unsigned long)d.esr,
                   (unsigned)d.f1_status[0], (unsigned long)d.f1_count[0], (unsigned)d.no_rx[0],
                   (unsigned)d.f1_status[1], (unsigned long)d.f1_count[1], (unsigned)d.no_rx[1]);
}

#if host_debug==1 && HT_AUTO_TEST==1
/**
  * @brief  组一帧下行命令并经 USB 发出(模拟上位机)
  * @note   小端布局与 host_comm.h 协议一致; RESERVED[10] 填 0(代替 CRC);
  *         发送失败(BUSY/未枚举)计入 usb0.stats, 打印 [FAIL]
  */
static void HostTest_Send(uint8_t flags, int32_t x_um, int32_t y_um,
                          uint8_t grip_cmd, const char *tag)
{
  ht_frame[0] = HOST_SOF0;
  ht_frame[1] = HOST_SOF1;
  ht_frame[2] = HOST_VER;
  ht_frame[3] = HOST_TYPE_CMD;
  ht_frame[4] = flags;
  ht_frame[5] = (uint8_t)(s_ht_seq & 0xFFU);          /* SEQ 低字节 */
  ht_frame[6] = (uint8_t)((s_ht_seq >> 8) & 0xFFU);
  ht_frame[7]  = (uint8_t)(s_ht_round);               /* TASK_ID 低字节=轮次 */
  ht_frame[8]  = (uint8_t)(HT_TEST_TASK_ID >> 8);
  ht_frame[9]  = (uint8_t)(HT_TEST_TASK_ID >> 16);
  ht_frame[10] = (uint8_t)(HT_TEST_TASK_ID >> 24);
  ht_frame[11]  = (uint8_t)(x_um & 0xFFU);            /* X 小端 */
  ht_frame[12]  = (uint8_t)((x_um >> 8) & 0xFFU);
  ht_frame[13]  = (uint8_t)((x_um >> 16) & 0xFFU);
  ht_frame[14]  = (uint8_t)((x_um >> 24) & 0xFFU);
  ht_frame[15]  = (uint8_t)(y_um & 0xFFU);            /* Y 小端 */
  ht_frame[16]  = (uint8_t)((y_um >> 8) & 0xFFU);
  ht_frame[17]  = (uint8_t)((y_um >> 16) & 0xFFU);
  ht_frame[18]  = (uint8_t)((y_um >> 24) & 0xFFU);
  ht_frame[19]  = grip_cmd;                           /* GRIP_CMD */
  ht_frame[20]  = 0U;                                 /* TIMEOUT 低字节: 0=不检查 */
  ht_frame[21]  = 0U;
  for (uint8_t i = 22U; i < HOST_FRAME_LEN; i++)      /* RESERVED[10] 填 0 */
  {
    ht_frame[i] = 0U;
  }

  if (USB_Transmit_Data(ht_frame, HOST_FRAME_LEN) != USBD_OK)
  {
    UART_Port_Printf(&uart1_port, "[host] [FAIL] tx busy/not-enumerated (%s)\r\n", tag);
    return;
  }
  s_ht_seq++;
  UART_Port_Printf(&uart1_port, "[host] TX seq=%u %s\r\n", (unsigned)s_ht_seq, tag);
}
#endif

void HostComm_Debug_Init(void)
{
    /* 上位机通讯(32B 帧协议, USB CDC): 内部完成 MotionSys_XY_Init(幂等,
       含反馈轮询+轨迹节拍订阅) -> Grip_Init(夹爪双舵机, 上电张开) ->
       USB_Init 绑定协议回调 -> 订阅 TIM7 超时看门狗节拍(事件触发上报, 无周期心跳)。
       必须在 Task_IT_Init 之后; 与 usb_debug/servo_debug/motion_debug/grip_debug 互斥 */
    HostComm_Init();
#if (HT_AUTO_TEST == 1)
    s_ht_state = HT_INIT;
    s_ht_step  = 0U;
    s_ht_tick  = HAL_GetTick();
    s_ht_round = 0U;
    s_ht_seq   = 0U;
    UART_Port_Printf(&uart1_port,
                     "[host] init ok, frame protocol v1 over usb-cdc | self-test: wait link then auto-send XY moves\r\n");
#else
    UART_Port_Printf(&uart1_port,
                     "[host] init ok, frame protocol v1 over usb-cdc | passive mode: send frames from PC serial tool\r\n");
#endif
}

void HostComm_Debug_Run(uint32_t now)
{
    /* ---- 第9层 host_debug: 上位机通讯主循环服务 + 主机联调测试 ----
       HostComm_Poll: 排空命令队列分发执行 -> 夹爪/任务结果判定 -> 状态上报;
       组帧/校验/ACK 在 USB 中断里完成(HostComm_OnRx), 此处只做执行侧。
       本测试模拟"上位机": 经 USB 发下行帧驱动 XY(本机回环, 电机会动!) */
    HostComm_Poll();

    /* F1(QPos 参数)应答状态: host_comm 每段运动前重发 F1, 这里在应答计数
       变化时打一行 —— st: 02=生效, E2=参数被拒, EE=格式错, 其他打 hex;
       计数一直不涨 = 驱动器压根没回(F1 丢失的老根因: 上电未就绪 -> 0xFC
       按相对模式累加跑飞)。与 motion_debug 的 F1 打印同口径 */
    {
        static uint32_t s_hf1_seen[2] = {0U, 0U};

        for (uint8_t mi = 0U; mi < 2U; mi++)
        {
            uint32_t n = StepMotor_ZDT[mi].f1_count;

            if (n != s_hf1_seen[mi])
            {
                s_hf1_seen[mi] = n;
                UART_Port_Printf(&uart1_port,
                                 "[host] F1 reply %c st=%02X n=%lu\r\n",
                                 (mi == 0U) ? 'A' : 'B',
                                 (unsigned)StepMotor_ZDT[mi].f1_status,
                                 (unsigned long)n);
            }
        }
    }

#if (HT_AUTO_TEST == 1)
    {
        static uint32_t s_ht_last_print = 0U;
        HostCommStats_t st;
        float ax, ay, cx, cy;

        switch (s_ht_state)
        {
        case HT_INIT:
            /* 等首帧上报发出 = USB 已枚举可用(Init 里 report_due=1 首圈即发) */
            if (usb0.stats.tx_count > 0U || now - s_ht_tick >= 5000U)
            {
                if (usb0.stats.tx_count == 0U)
                {
                    UART_Port_Printf(&uart1_port, "[host] [FAIL] no tx in 5s, usb not enumerated?\r\n");
                }
                s_ht_state = HT_STEP;
                s_ht_step  = 0U;
                s_ht_tick  = now;
            }
            break;

        case HT_STEP:
            if (now - s_ht_tick < HT_WAIT_MS)
            {
                break;
            }
            s_ht_tick = now;
            s_ht_round++; /* 每轮 TASK_ID 低字节+1, 避免 SEQ/TASK 复用歧义 */
            switch (s_ht_step)
            {
            case 0:
                HostTest_Send(HOST_FLAG_CLEAR, 0, 0, HOST_GRIP_HOLD, "clear alarm");
                break;
            case 1:
                HostTest_Send(HOST_FLAG_MOTION, 40000, 0, HOST_GRIP_HOLD, "move (40,0) pick");
                break;
            case 2:
                HostTest_Send(HOST_FLAG_GRIP, 0, 0, HOST_GRIP_CLOSE, "grip close");
                break;
            case 3:
                HostTest_Send(HOST_FLAG_MOTION, 0, 40000, HOST_GRIP_HOLD, "move (0,40) place");
                break;
            case 4:
                HostTest_Send(HOST_FLAG_GRIP, 0, 0, HOST_GRIP_OPEN, "grip open (place)");
                break;
            case 5:
                /* 不发任何结束标志: 等设备按顺序模板自动判成功并补发 TASK_DONE_EVENT */
                UART_Port_Printf(&uart1_port, "[host] wait auto task-done ...\r\n");
                break;
            case 6:
                HostTest_Send(HOST_FLAG_MOTION, 0, 0, HOST_GRIP_HOLD, "return (0,0)");
                break;
            default:
                s_ht_state = HT_GAP;
                s_ht_tick  = now;
                break;
            }
            s_ht_step++;
            break;

        case HT_GAP:
            if (now - s_ht_tick >= HT_ROUND_GAP_MS)
            {
                s_ht_state = HT_STEP;
                s_ht_step  = 0U;
                s_ht_tick  = now;
            }
            break;

        default:
            s_ht_state = HT_INIT;
            break;
        }

        /* 1s 状态行: 协议态/运动态/位置/统计(对照 0x81 事件帧人工判读) */
        if (now - s_ht_last_print >= 1000U)
        {
            s_ht_last_print = now;
            HostComm_GetStats(&st);
            MotionSys_XY_GetActualPos(&ax, &ay);
            MotionSys_XY_GetCmdPos(&cx, &cy);
            HostComm_PrintDiag();

            UART_Port_Printf(&uart1_port,
                             "[host] r=%u st=%u step=%u | act=(%ld,%ld) cmd=(%ld,%ld)um mst=%d busy=%d | rx=%lu drop=%lu dup=%lu | usb tx=%lu rx=%lu err=%lu\r\n",
                             (unsigned)s_ht_round, (unsigned)s_ht_state, (unsigned)s_ht_step,
                             (long)(ax * 1000.0f + (ax >= 0.0f ? 0.5f : -0.5f)),
                             (long)(ay * 1000.0f + (ay >= 0.0f ? 0.5f : -0.5f)),
                             (long)(cx * 1000.0f + (cx >= 0.0f ? 0.5f : -0.5f)),
                             (long)(cy * 1000.0f + (cy >= 0.0f ? 0.5f : -0.5f)),
                             (int)MotionSys_XY_GetState(), (int)MotionSys_XY_IsBusy(),
                             (unsigned long)st.rx_frames, (unsigned long)st.rx_drop,
                             (unsigned long)st.rx_dup,
                             (unsigned long)usb0.stats.tx_count,
                             (unsigned long)usb0.stats.rx_count,
                             (unsigned long)usb0.stats.tx_error);
        }
    }
#else
    {
        static uint32_t s_ht_last_print = 0U;
        HostCommStats_t st;
        float ax, ay, cx, cy;

        /* 被动模式: 1s 状态行(位置/运动态/受理统计), 不发任何下行帧
           act=反馈实际位置, cmd=参考(流式下发目标): 两者分离可判"驱动器
           跟不上参考"还是"参考本身走慢"(act 验证项: 停稳后 cmd≈act) */
        if (now - s_ht_last_print >= 1000U)
        {
            s_ht_last_print = now;
            HostComm_GetStats(&st);
            MotionSys_XY_GetActualPos(&ax, &ay);
            MotionSys_XY_GetCmdPos(&cx, &cy);
            HostComm_PrintDiag();

            UART_Port_Printf(&uart1_port,
                             "[host] passive | act=(%ld,%ld) cmd=(%ld,%ld)um mst=%d busy=%d | rx=%lu drop=%lu dup=%lu | usb tx=%lu rx=%lu err=%lu\r\n",
                             (long)(ax * 1000.0f + (ax >= 0.0f ? 0.5f : -0.5f)),
                             (long)(ay * 1000.0f + (ay >= 0.0f ? 0.5f : -0.5f)),
                             (long)(cx * 1000.0f + (cx >= 0.0f ? 0.5f : -0.5f)),
                             (long)(cy * 1000.0f + (cy >= 0.0f ? 0.5f : -0.5f)),
                             (int)MotionSys_XY_GetState(), (int)MotionSys_XY_IsBusy(),
                             (unsigned long)st.rx_frames, (unsigned long)st.rx_drop,
                             (unsigned long)st.rx_dup,
                             (unsigned long)usb0.stats.tx_count,
                             (unsigned long)usb0.stats.rx_count,
                             (unsigned long)usb0.stats.tx_error);
        }
    }
#endif
}

#endif /* host_debug == 1 */
