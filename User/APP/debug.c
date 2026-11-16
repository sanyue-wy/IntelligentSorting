//
// Created by wy on 2026/9/25.
//

#include "debug.h"
#include "drv_tim.h"
#include "task_it.h"
#include <string.h>
#include "debug_shared.h"
#include "servo_debug.h"
#include "grip_debug.h"
#include "vofa_debug.h"
#include "drv_uart_debug.h"
#include "stepmotor_debug.h"
#include "motion_sys_XY_debug.h"
#include "storage_debug.h"
#include "drv_usb_debug.h"
#include "drv_can_debug.h"
#include "tray_debug.h"
#include "dji_3508_debug.h"


/*==============================================================================
 * 分层检测: 从底层往上一步步来, 每次只把 debug.h 里对应宏改成 1,
 * 观察 USART1(115200) 打印的 [PASS]/[FAIL] 与统计数据。
 *
 *   第1层 uart_debug      USART1 收发自检 + 手动回显
 *   第2层 can_debug       CAN1 发送 / 接收统计 / 总线错误
 *   第3层 usb_debug       USB CDC 虚拟串口
 *   第4层 vofa_debug      VOFA+ 波形 + 在线调参
 *   第5层 stepmotor_debug ZDT 步进电机(依赖 CAN1, 电机会动!)
 *   第6层 dji_motor_debug DJI 3508: 1s转60度闭环检测(6步x60°=360°往复回零, 电机会转!)
 *   第6.1层 dji_vofa_debug DJI 3508 VOFA+ 位置闭环 PID 在线调参(电机会转!)
 *   第7层 servo_debug     舵机 0~270° 扫描: 上扫/下扫 + 越界钳位核对(舵机会动!)
 *   第10层 grip_debug     夹爪机构(双舵机): Z 轴升降 + 开合, 逐通道脉宽核对(舵机会动!)
 *   第11层 storage_debug  旋转储物盘(3508 直驱): 6 格逐格转位 + 最短路径核对(电机会转!)
 *
 * 公共部分(TIM7 1ms 节拍 + UART/CAN 驱动接入, 由 task_it.c 统一注册)不受宏控制, 始终初始化。
 *============================================================================*/


//数据结构区域








#if host_debug==1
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
#endif



#if full_motion_debug==1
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
#endif

/* Private function prototypes -----------------------------------------------*/
#if host_debug==1 && HT_AUTO_TEST==1
static void HostTest_Send(uint8_t flags, int32_t x_um, int32_t y_um,
                          uint8_t grip_cmd, const char *tag);
#endif

/* 首次运动诊断行(两种模式共用): CAN 邮箱/ESR + A/B 电机 F1(QPos)应答状态 */
#if host_debug==1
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
#endif

/* Exported functions ---------------------------------------------------------*/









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

#if msgcenter_debug==1
static uint32_t s_mc_pass_cnt = 0;
static uint32_t s_mc_fail_cnt = 0;

static void MC_Test_Assert(const char *name, uint8_t condition)
{
    if (condition)
    {
        s_mc_pass_cnt++;
        UART_Port_Printf(&uart1_port, "[msgcenter] %s -> [PASS]\r\n", name);
    }
    else
    {
        s_mc_fail_cnt++;
        UART_Port_Printf(&uart1_port, "[msgcenter] %s -> [FAIL]\r\n", name);
    }
}

static void Debug_MsgCenter_Init(void)
{
    UART_Port_Printf(&uart1_port, "\r\n[msgcenter] === Message Center Unit Tests Begin ===\r\n");
    s_mc_pass_cnt = 0;
    s_mc_fail_cnt = 0;

    /* TC1: 参数有效性边界 */
    uint8_t tc1_ok = (PubRegister(NULL, 4) == NULL) &&
                     (PubRegister("tc1_zero_len", 0) == NULL) &&
                     (PubRegister("tc1_name_over_32_bytes_limit_01234567890", 4) == NULL) &&
                     (SubRegister(NULL, 4) == NULL);
    MC_Test_Assert("TC1: Parameter Validation (NULL/0/overflow)", tc1_ok);

    /* TC2: 订阅先于发布注册的时序解耦 */
    Subscriber_t *sub_tc2 = SubRegister("tc2_order", sizeof(uint32_t));
    Publisher_t  *pub_tc2 = PubRegister("tc2_order", sizeof(uint32_t));
    Publisher_t  *pub_tc2_mismatch = PubRegister("tc2_order", sizeof(uint16_t));
    uint8_t tc2_ok = (sub_tc2 != NULL) && (pub_tc2 != NULL) &&
                     (pub_tc2->pub_registered_flag == 1) &&
                     (pub_tc2_mismatch == NULL);
    MC_Test_Assert("TC2: Registration Sequence & Len Check", tc2_ok);

    /* TC3: 基础 1 对 1 收发与数据正确性 */
    Publisher_t  *pub_tc3 = PubRegister("tc3_1to1", sizeof(uint32_t));
    Subscriber_t *sub_tc3 = SubRegister("tc3_1to1", sizeof(uint32_t));
    uint32_t tx_val3 = 0x12345678U;
    uint32_t rx_val3 = 0U;
    uint8_t push3_ok = PubPushMessage(pub_tc3, &tx_val3);
    uint8_t get3_ok1 = SubGetMessage(sub_tc3, &rx_val3);
    uint8_t get3_ok2 = SubGetMessage(sub_tc3, &rx_val3); /* 再次出队应为空 */
    uint8_t tc3_ok = (push3_ok == 1) && (get3_ok1 == 1) && (rx_val3 == tx_val3) && (get3_ok2 == 0);
    MC_Test_Assert("TC3: Single Topic 1-to-1 Pub/Sub", tc3_ok);

    /* TC4: 1 对多广播 (2 个订阅者独立出队) */
    Publisher_t  *pub_tc4 = PubRegister("tc4_broadcast", sizeof(uint16_t));
    Subscriber_t *sub_tc4_a = SubRegister("tc4_broadcast", sizeof(uint16_t));
    Subscriber_t *sub_tc4_b = SubRegister("tc4_broadcast", sizeof(uint16_t));
    uint16_t tx_val4 = 0xABCDU;
    uint16_t rx_val4_a = 0U, rx_val4_b = 0U;
    uint8_t push4_cnt = PubPushMessage(pub_tc4, &tx_val4);
    uint8_t get4_a = SubGetMessage(sub_tc4_a, &rx_val4_a);
    uint8_t get4_b = SubGetMessage(sub_tc4_b, &rx_val4_b);
    uint8_t tc4_ok = (push4_cnt == 2) && (get4_a == 1) && (get4_b == 1) &&
                     (rx_val4_a == tx_val4) && (rx_val4_b == tx_val4);
    MC_Test_Assert("TC4: 1-to-Many Broadcasting", tc4_ok);

    /* TC5: 多话题数据隔离性 */
    Publisher_t  *pub_tc5_x = PubRegister("tc5_topic_x", sizeof(uint8_t));
    Publisher_t  *pub_tc5_y = PubRegister("tc5_topic_y", sizeof(uint8_t));
    Subscriber_t *sub_tc5_x = SubRegister("tc5_topic_x", sizeof(uint8_t));
    Subscriber_t *sub_tc5_y = SubRegister("tc5_topic_y", sizeof(uint8_t));
    uint8_t tx_x = 0x55U, tx_y = 0xAAU;
    uint8_t rx_x = 0U, rx_y = 0U;
    PubPushMessage(pub_tc5_x, &tx_x);
    PubPushMessage(pub_tc5_y, &tx_y);
    SubGetMessage(sub_tc5_x, &rx_x);
    SubGetMessage(sub_tc5_y, &rx_y);
    uint8_t tc5_ok = (rx_x == 0x55U) && (rx_y == 0xAAU);
    MC_Test_Assert("TC5: Multi-Topic Data Isolation", tc5_ok);

    /* TC6: 满队覆盖策略 (FIFO Overwrite, 队列深度=1时覆盖前值保留最新值) */
    Publisher_t  *pub_tc6 = PubRegister("tc6_overwrite", sizeof(uint32_t));
    Subscriber_t *sub_tc6 = SubRegister("tc6_overwrite", sizeof(uint32_t));
    uint32_t v6_first = 0x11111111U;
    uint32_t v6_second = 0x22222222U;
    uint32_t rx_v6 = 0U;
    PubPushMessage(pub_tc6, &v6_first);
    PubPushMessage(pub_tc6, &v6_second);
    uint8_t get6_ok = SubGetMessage(sub_tc6, &rx_v6);
    uint8_t get6_empty = SubGetMessage(sub_tc6, &rx_v6);
    uint8_t tc6_ok = (get6_ok == 1) && (rx_v6 == v6_second) && (get6_empty == 0);
    MC_Test_Assert("TC6: FIFO Overwrite Latest Message", tc6_ok);

    /* TC7: 空队列读取边界安全 */
    Subscriber_t *sub_tc7 = SubRegister("tc7_empty", sizeof(uint32_t));
    uint32_t rx_v7 = 0x99999999U;
    uint8_t get7_ok = SubGetMessage(sub_tc7, &rx_v7);
    uint8_t tc7_ok = (get7_ok == 0) && (rx_v7 == 0x99999999U);
    MC_Test_Assert("TC7: Empty Queue Read Boundary", tc7_ok);

    UART_Port_Printf(&uart1_port,
                     "[msgcenter] === Unit Tests Finished: %lu PASS, %lu FAIL ===\r\n\r\n",
                     (unsigned long)s_mc_pass_cnt, (unsigned long)s_mc_fail_cnt);
}
#endif

void debug_init(void)
{
    /* ---- 公共底层: 所有层都依赖 (基础外设已在 main.c/RTOS 启动前初始化) ---- */
#if can_loopback==1
    /* CAN 环回自检: 片上自发自收, 信号不出芯片 —— 与收发器/接线/电机无关。
       通过 = 固件与 CAN 外设完好, 问题在板子外面; 失败 = 才查固件/CAN 外设 */
    hcan1.Init.Mode = CAN_MODE_LOOPBACK;
    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }
#endif

    MotionSys_Debug_Init();

#if host_debug==1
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
#endif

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

#if msgcenter_debug==1
    Debug_MsgCenter_Init();
#endif

#if full_motion_debug==1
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
#endif
}

//死循环内运行的
void debug_run(void)
{
    uint32_t now = HAL_GetTick();
#if uart_debug==0 && can_debug==0 && usb_debug==0 && vofa_debug==0 \
    && stepmotor_debug==0 && dji_motor_debug==0 && dji_vofa_debug==0 && servo_debug==0 && grip_debug==0 \
    && storage_debug==0 && tray_debug==0 && motion_debug==0 && host_debug==0 && msgcenter_debug==0 \
    && full_motion_debug==0
    (void)now; /* 所有层都关闭时消 unused 警告 */
#endif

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
#if host_debug==1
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
#endif

#if msgcenter_debug==1
    {
        static uint32_t s_last_mc = 0;
        if (now - s_last_mc >= 1000U)
        {
            s_last_mc = now;
            UART_Port_Printf(&uart1_port,
                             "[msgcenter] loop heartbeat | pass=%lu fail=%lu\r\n",
                             (unsigned long)s_mc_pass_cnt, (unsigned long)s_mc_fail_cnt);
        }
    }
#endif

#if full_motion_debug==1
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
#endif
}
