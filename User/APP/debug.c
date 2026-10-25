//
// Created by wy on 2026/9/25.
//

#include "debug.h"
#include "drv_tim.h"
#include "task_it.h"
#include <string.h>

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
#if vofa_debug==1
static PID_Controller_t s_vofa_pid;   /* 速度环测试实例 */
static float s_vofa_speed_target = 0; /* VOFA 命令 Spe 写入这里 */
#endif

#if stepmotor_debug==1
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
#endif

#if can_debug==1 || stepmotor_debug==1 || dji_motor_debug==1
static struct {
    volatile uint32_t count;    /* 收到帧总数 */
    volatile uint16_t id;       /* 最后一帧 ID */
    volatile uint8_t  dlc;      /* 最后一帧长度 */
    uint8_t           data[8];  /* 最后一帧数据 */
} s_can_rx;
#endif

#if dji_motor_debug==1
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

/* newlib-nano 无 float printf, 定点转 0.1 度输出 */
static inline long DJ_ToDeci(float deg)
{
    return (long)((deg >= 0.0f) ? (deg * 10.0f + 0.5f) : (deg * 10.0f - 0.5f));
}

static inline long DJ_Abs(long v)
{
    return (v < 0L) ? -v : v;
}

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
#endif

#if dji_vofa_debug==1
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
#endif

#if servo_debug==1
/* ---- 第7层 servo_debug: 舵机 0~270° 扫描, 回读 CCR 核对脉宽 ---- */
#define SERVO_TEST_FREQ_HZ   50U   /* 与 servo.c 的 SERVO_FREQ_HZ 一致 */
#define SERVO_TEST_TOL_US    20U   /* 回读脉宽与期望的允许误差(µs) */
#define SERVO_TEST_STEP_DEG  15    /* 扫描步进(度), 270/15 = 18 步 */
#define SERVO_TEST_STEP_MS   150U  /* 每步间隔(ms), 全程约 5.4s */
typedef enum {
    SV_ST_START = 0,  /* 三通道送 0°, 开始上扫 */
    SV_ST_UP,         /* 0° -> 270° 每步 +15° */
    SV_ST_DOWN,       /* 270° -> 0° 每步 -15° */
    SV_ST_CLAMP_LO,   /* 送 -50°: 应被钳到 0°(500µs) */
    SV_ST_CLAMP_HI,   /* 送 320°: 应被钳到 270°(2500µs) */
    SV_ST_REPORT      /* 汇总 [PASS]/[FAIL], 1s 后开始新一轮 */
} ServoTestState_t;
static const uint32_t s_sv_ch[3] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3};
static ServoTestState_t s_sv_state = SV_ST_START;
static uint32_t s_sv_tick = 0;
static int16_t  s_sv_angle = 0;   /* 扫描步进的当前角度 */
static uint32_t s_sv_steps = 0;   /* 已核对步数 */
static uint32_t s_sv_err   = 0;   /* 有通道不一致的步数 */
#endif

#if grip_debug==1
/* ---- 第10层 grip_debug: 夹爪机构(双舵机: 舵机1 Z 轴升降 + 舵机2 开合) ----
   每步两拍: 下发后立刻核对(回报角度 / 该通道 CCR 回读脉宽 / 忙碌标志)
   -> 等动作时长走完 -> 到位核对(角度 + 脉宽 + 终态)。
   判据: 期望角度、模块回报角度、回读脉宽(±容差)三者一致, 且忙碌标志
   动作中置起、到位后自动落下 -> 轮末汇总 [PASS]/[FAIL]。(舵机会动!) */
#define GRIP_TEST_FREQ_HZ  50U    /* 与 servo.c 的 SERVO_FREQ_HZ 一致 */
#define GRIP_TEST_TOL_US   20U    /* 回读脉宽与期望值的允许误差(µs) */
#define GRIP_TEST_TO_MS    3000U  /* 单步超时(动作时长估算留足富余) */
#define GRIP_TEST_GAP_MS   2000U  /* 轮末间隔 */
typedef enum {
    GT_INIT = 0,      /* 等上电姿态就绪, 开一轮 */
    GT_Z_DOWN,        /* Z 轴降到取件位 */
    GT_Z_UP,          /* Z 轴升回安全位 */
    GT_JAW_OPEN,      /* 夹爪张开 */
    GT_JAW_CLOSE_MAX, /* 夹爪 100% 力度闭合 */
    GT_JAW_CLOSE_MIN, /* 夹爪 0% 力度闭合(保底轻夹行程) */
    GT_CLAMP,         /* 越界钳位 + 非法力度拒绝 */
    GT_REPORT         /* 轮末汇总, 间隔后开下一轮 */
} GripTestState_t;
static GripTestState_t s_gt_state = GT_INIT;
static uint32_t s_gt_tick;
static uint8_t  s_gt_sent;  /* 当前步已下发(区分"下发核对"与"到位核对"两拍) */
static uint32_t s_gt_steps; /* 一轮内核对步数 */
static uint32_t s_gt_err;   /* 一轮内不一致步数 */
#endif

#if motion_debug==1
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
#endif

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

#if storage_debug==1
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
#endif

#if tray_debug==1
/* ---- 第12层 tray_debug: 旋转托盘(单舵机, 仅旋转) --------------------------
   每步两拍: 下发后立刻核对(回报角度 / CH3 CCR 回读脉宽 / 忙碌标志置起)
   -> 等动作时长走完 -> 到位核对(角度 + 脉宽 + 状态回 IDLE)。

   判据: 期望角度、模块回报角度、回读脉宽(±容差)三者一致, 且忙碌标志
   动作中置起、到位后自动落下 -> 轮末汇总 [PASS]/[FAIL]。
   托盘是开环舵机, 没有位置反馈, 回读 PWM 比较值是唯一能独立验证"输出
   真的变了"的手段(与 servo_debug/grip_debug 同思路)。

   注意: 本层会让托盘整程转动, 先确认托盘上无遮挡/走线不受限。
   与 servo_debug 部分重叠(都驱动 TIM1 通道), 本层只用 CH3。 */
#define TRAY_TEST_FREQ_HZ  50U    /* 与 servo.c 的 SERVO_FREQ_HZ 一致 */
#define TRAY_TEST_TOL_US   20U    /* 回读脉宽与期望值的允许误差(µs) */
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
#if can_debug==1 || stepmotor_debug==1 || dji_motor_debug==1
static void Debug_CanRxCallback(CAN_BusObject *bus, CAN_RxHeaderTypeDef *header, uint8_t *data);
#endif
#if uart_debug==1
static void Debug_UartRxCallback(UART_PortObject *port, uint8_t *data, uint16_t size);
#endif
#if usb_debug==1
static void Debug_UsbRxCallback(uint8_t *buf, uint16_t len);
#endif
#if servo_debug==1
static uint32_t Debug_ServoReadPulseUs(uint32_t channel);
static void Debug_ServoSetAndCheck(int16_t angle);
#endif
#if grip_debug==1
static uint32_t Debug_GripReadPulseUs(uint32_t channel);
static uint32_t Debug_GripExpPulseUs(uint16_t deg);
static uint8_t  Debug_GripPulseOk(const char *tag, uint32_t channel, uint16_t deg);
static void     GripTest_Report(const char *tag, uint8_t ok);
#endif
#if storage_debug==1
static long SG_ToDeci(float deg);
static long SG_Abs(long v);
static void StorageTest_Report(const char *tag, uint8_t ok);
static void StorageTest_Status(const char *tag);
#endif
#if tray_debug==1
static uint32_t Debug_TrayReadPulseUs(uint32_t channel);
static uint32_t Debug_TrayExpPulseUs(uint16_t deg);
static uint8_t  Debug_TrayPulseOk(const char *tag, uint16_t deg);
static void     TrayTest_Report(const char *tag, uint8_t ok);
#endif
#if motion_debug==1
static long   MT_ToUm(float v);
static long   MT_Abs(long v);
static void   MotionTest_Check(const char *tag);
static void   MotionTest_Fail(const char *why);
#endif
#if full_motion_debug==1
static long FMT_ToCenti(float v)
{
  return (long)((v >= 0.0f) ? (v * 100.0f + 0.5f) : (v * 100.0f - 0.5f));
}

static long FMT_Abs(long v)
{
  return (v < 0L) ? -v : v;
}
#endif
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

#if can_debug==1 || stepmotor_debug==1 || dji_motor_debug==1
/**
  * @brief  CAN 兜底接收回调(中断上下文): 只缓存最新一帧, 不做任何打印
  */
static void Debug_CanRxCallback(CAN_BusObject *bus, CAN_RxHeaderTypeDef *header, uint8_t *data)
{
  (void)bus;
  s_can_rx.count++;
  s_can_rx.id  = (uint16_t)((header->IDE == CAN_ID_EXT) ? header->ExtId : header->StdId);
  s_can_rx.dlc = header->DLC;
  memcpy(s_can_rx.data, data, 8U);
}
#endif

#if uart_debug==1
/**
  * @brief  USART1 接收回调(中断上下文): 原样回显, 方便串口助手手动发字节验证
  * @note   DMA 发送非阻塞; 上一帧没发完则本段丢弃
  */
static void Debug_UartRxCallback(UART_PortObject *port, uint8_t *data, uint16_t size)
{
  (void)UART_Port_Send(port, data, size);
}
#endif

#if usb_debug==1
/**
  * @brief  USB CDC 接收回调(中断上下文): 原样回显, PC 端 COM 口发什么收什么
  * @note   上一帧没发完(CDC_Transmit_FS 返回 USBD_BUSY)则本段丢弃,
  *         由 USB_Transmit_Data 计入 stats.tx_error
  */
static void Debug_UsbRxCallback(uint8_t *buf, uint16_t len)
{
  (void)USB_Transmit_Data(buf, len);
}
#endif

#if servo_debug==1
/**
  * @brief  回读 TIM1 CHx 当前输出脉宽(µs): CCR 高电平计数 -> 微秒
  * @note   周期取 ARR 寄存器(drv_pwm 已按 50Hz 重算), 频率须与 servo.c 一致
  */
static uint32_t Debug_ServoReadPulseUs(uint32_t channel)
{
  uint32_t ticks  = __HAL_TIM_GET_COMPARE(&htim1, channel);
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;

  if (period <= 1U)
  {
    return 0U;
  }
  return (uint32_t)(((uint64_t)ticks * 1000000U) / ((uint64_t)period * SERVO_TEST_FREQ_HZ));
}

/**
  * @brief  三路同送 angle, 逐通道核对实际脉宽与期望值
  * @note   期望值按 0~270 钳位后的角度计算, 与 servo.c 换算同式,
  *         因此越界入参顺带覆盖 Servo_SetAngle_270 的钳位行为;
  *         不一致的通道当场打 [FAIL], 步统计累入 s_sv_err
  */
static void Debug_ServoSetAndCheck(int16_t angle)
{
  int16_t clamped = angle;
  int32_t expected;
  uint32_t bad = 0;

  if (clamped > SERVO_ANGLE_270_MAX) clamped = SERVO_ANGLE_270_MAX;
  if (clamped < 0)                   clamped = 0;
  expected = (int32_t)SERVO_MIN_US +
             ((int32_t)clamped * ((int32_t)SERVO_MAX_US - (int32_t)SERVO_MIN_US)) / SERVO_ANGLE_270_MAX;

  for (uint8_t i = 0; i < 3U; i++)
  {
    uint32_t actual;
    int32_t  diff;

    Servo_SetAngle_270(s_sv_ch[i], angle);
    actual = Debug_ServoReadPulseUs(s_sv_ch[i]);
    diff   = (int32_t)actual - expected;
    if (diff < 0)
    {
      diff = -diff;
    }
    if (diff > (int32_t)SERVO_TEST_TOL_US)
    {
      bad++;
      UART_Port_Printf(&uart1_port,
                       "[servo] [FAIL] ch%u ang=%d exp=%ldus act=%ldus\r\n",
                       (unsigned)(i + 1U), (int)angle, (long)expected, (long)actual);
    }
  }

  s_sv_steps++;
  if (bad != 0U)
  {
    s_sv_err++;
  }
  UART_Port_Printf(&uart1_port,
                   "[servo] ang=%d exp=%ldus %s | steps=%lu err=%lu\r\n",
                   (int)angle, (long)expected, (bad == 0U) ? "[ok]" : "[BAD]",
                   (unsigned long)s_sv_steps, (unsigned long)s_sv_err);
}
#endif

#if grip_debug==1
/**
  * @brief  回读 TIM1 CHx 当前输出脉宽(µs)
  * @note   与 Debug_ServoReadPulseUs 同式: 周期取 ARR 寄存器(drv_pwm 已按
  *         50Hz 重算), 频率须与 servo.c 一致
  */
static uint32_t Debug_GripReadPulseUs(uint32_t channel)
{
  uint32_t hw_ch  = Servo_GetHwChannel((ServoChannel_e)channel);
  uint32_t ticks  = __HAL_TIM_GET_COMPARE(&htim1, hw_ch);
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;

  if (period <= 1U)
  {
    return 0U;
  }
  return (uint32_t)(((uint64_t)ticks * 1000000U) / ((uint64_t)period * GRIP_TEST_FREQ_HZ));
}

/**
  * @brief  角度 -> 期望脉宽(µs), 与 servo.c 的 0~270° 换算同式
  */
static uint32_t Debug_GripExpPulseUs(uint16_t deg)
{
  if (deg > SERVO_ANGLE_270_MAX)
  {
    deg = SERVO_ANGLE_270_MAX;
  }
  return (uint32_t)((int32_t)SERVO_MIN_US +
                    ((int32_t)deg * ((int32_t)SERVO_MAX_US - (int32_t)SERVO_MIN_US)) /
                    SERVO_ANGLE_270_MAX);
}

/**
  * @brief  核对某通道回读脉宽与期望角度是否一致(不一致当场打 [FAIL] 明细)
  * @retval 1 一致(±GRIP_TEST_TOL_US); 0 不一致
  */
static uint8_t Debug_GripPulseOk(const char *tag, uint32_t channel, uint16_t deg)
{
  uint32_t exp  = Debug_GripExpPulseUs(deg);
  uint32_t act  = Debug_GripReadPulseUs(channel);
  int32_t  diff = (int32_t)act - (int32_t)exp;
  uint8_t  ok;

  if (diff < 0)
  {
    diff = -diff;
  }
  ok = (diff <= (int32_t)GRIP_TEST_TOL_US) ? 1U : 0U;
  if (!ok)
  {
    UART_Port_Printf(&uart1_port,
                     "[grip] [FAIL] %s: ch%lu deg=%u exp=%ldus act=%ldus\r\n",
                     tag, (unsigned long)(channel + 1U), (unsigned)deg,
                     (long)exp, (long)act);
  }
  return ok;
}

/* 记一次核对结果并打印(轮内计数, 轮末汇总) */
static void GripTest_Report(const char *tag, uint8_t ok)
{
  s_gt_steps++;
  if (!ok)
  {
    s_gt_err++;
  }
  UART_Port_Printf(&uart1_port, "[grip] %s %s | steps=%lu err=%lu\r\n",
                   tag, (ok != 0U) ? "[ok]" : "[FAIL]",
                   (unsigned long)s_gt_steps, (unsigned long)s_gt_err);
}
#endif

#if storage_debug==1
/* newlib-nano 无 float printf: 角度一律 x10 变整数打印(0.1° 分辨率) */
static long SG_ToDeci(float deg)
{
  float s = deg * 10.0f;
  return (long)((s >= 0.0f) ? (s + 0.5f) : (s - 0.5f));
}

static long SG_Abs(long v)
{
  return (v < 0L) ? -v : v;
}

/* 记一次核对结果并打印(轮内计数, 轮末汇总) */
static void StorageTest_Report(const char *tag, uint8_t ok)
{
  s_sg_steps++;
  if (!ok)
  {
    s_sg_err++;
  }
  UART_Port_Printf(&uart1_port, "[storage] %s %s | steps=%lu err=%lu\r\n",
                   tag, (ok != 0U) ? "[ok]" : "[FAIL]",
                   (unsigned long)s_sg_steps, (unsigned long)s_sg_err);
}

/* 状态行: 槽位/状态/角度(实际,目标)/误差 + 驱动反馈/编码器/速度/模式 ——
   卡住时用它定位(如 norx 涨 = 丢反馈; mode 不是 1 = 没进角度模式) */
static void StorageTest_Status(const char *tag)
{
  DJ_Motor_t *m = STORAGE_MOTOR;
  long ta = SG_ToDeci(Storage_GetTargetAngle());
  long aa = SG_ToDeci(Storage_GetActualAngle());
  long er = SG_ToDeci(Storage_GetAngleError());

  UART_Port_Printf(&uart1_port,
                   "[storage] %s: state=%d slot=%d tgt=%ld.%ld act=%ld.%ld err=%ld.%ld "
                   "| enc=%u spd=%d norx=%u mode=%d rx_once=%u\r\n",
                   tag,
                   (int)Storage_GetState(), (int)Storage_GetSlot(),
                   ta / 10L, SG_Abs(ta % 10L),
                   aa / 10L, SG_Abs(aa % 10L),
                   er / 10L, SG_Abs(er % 10L),
                   (unsigned)m->angle, (int)m->speed, (unsigned)m->no_rx_count,
                   (int)m->mode, (unsigned)m->rx_once);
}
#endif

#if tray_debug==1
/**
  * @brief  回读 TIM1 CHx 当前输出脉宽(µs)
  * @note   与 Debug_ServoReadPulseUs / Debug_GripReadPulseUs 同式。三处各自
  *         独立一份是沿用本工程"每层自包含、按宏裁剪"的写法(各层可单独打开,
  *         共享函数反而要在多个宏之间做组合守卫)。周期取 ARR 寄存器
  *         (drv_pwm 已按 50Hz 重算), 频率须与 servo.c 一致
  */
static uint32_t Debug_TrayReadPulseUs(uint32_t channel)
{
  uint32_t hw_ch  = Servo_GetHwChannel((ServoChannel_e)channel);
  uint32_t ticks  = __HAL_TIM_GET_COMPARE(&htim1, hw_ch);
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;

  if (period <= 1U)
  {
    return 0U;
  }
  return (uint32_t)(((uint64_t)ticks * 1000000U) / ((uint64_t)period * TRAY_TEST_FREQ_HZ));
}

/**
  * @brief  角度 -> 期望脉宽(µs), 与 servo.c 的 0~270° 换算同式
  */
static uint32_t Debug_TrayExpPulseUs(uint16_t deg)
{
  if (deg > SERVO_ANGLE_270_MAX)
  {
    deg = SERVO_ANGLE_270_MAX;
  }
  return (uint32_t)((int32_t)SERVO_MIN_US +
                    ((int32_t)deg * ((int32_t)SERVO_MAX_US - (int32_t)SERVO_MIN_US)) /
                    SERVO_ANGLE_270_MAX);
}

/**
  * @brief  核对 CH3 回读脉宽与期望角度是否一致(不一致当场打 [FAIL] 明细)
  * @retval 1 一致(±TRAY_TEST_TOL_US); 0 不一致
  */
static uint8_t Debug_TrayPulseOk(const char *tag, uint16_t deg)
{
  uint32_t exp  = Debug_TrayExpPulseUs(deg);
  uint32_t act  = Debug_TrayReadPulseUs(TRAY_SERVO_CH);
  int32_t  diff = (int32_t)act - (int32_t)exp;
  uint8_t  ok;

  if (diff < 0)
  {
    diff = -diff;
  }
  ok = (diff <= (int32_t)TRAY_TEST_TOL_US) ? 1U : 0U;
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
  s_tt_steps++;
  if (!ok)
  {
    s_tt_err++;
  }
  UART_Port_Printf(&uart1_port, "[tray] %s %s | steps=%lu err=%lu\r\n",
                   tag, (ok != 0U) ? "[ok]" : "[FAIL]",
                   (unsigned long)s_tt_steps, (unsigned long)s_tt_err);
}
#endif

#if motion_debug==1
/* mm -> µm(long, 四舍五入; newlib-nano 无 float printf, 一律整数打印) */
static long MT_ToUm(float v)
{
    float s = v * 1000.0f;
    return (long)((s >= 0.0f) ? (s + 0.5f) : (s - 0.5f));
}

static long MT_Abs(long v)
{
    return (v < 0L) ? -v : v;
}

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
    dcx = MT_Abs(MT_ToUm(cx - s_mt_exp_x));
    dcy = MT_Abs(MT_ToUm(cy - s_mt_exp_y));
    dax = MT_Abs(MT_ToUm(ax - s_mt_exp_x));
    day = MT_Abs(MT_ToUm(ay - s_mt_exp_y));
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
                     MT_ToUm(s_mt_exp_x), MT_ToUm(s_mt_exp_y),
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
#endif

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

#if motion_debug==1
    /* CoreXY 运动系统(仿 Voron/Klipper): 注册 A/B 电机 -> QPos 参数 -> 清零建原点。
       运动插补(1ms MotionSys_XY_Tick)与步进轮询(3ms StepMotor_Run)由 FreeRTOS MotorCtrlTask 统一调度 */
    MotionSys_XY_Init();
    UART_Port_Printf(&uart1_port, "[motion] corexy init ok, test loop: 8 legs + square\r\n");
#endif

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

#if can_debug==1 || stepmotor_debug==1 || dji_motor_debug==1
    can1_bus.on_rx = Debug_CanRxCallback;     /* 挂兜底回调, 收任意帧都缓存 */
#endif

#if uart_debug==1
    /* 手动验证: 串口助手(115200) 发任意字节, 应原样回显 */
    uart1_port.on_rx = Debug_UartRxCallback;
    UART_Port_Printf(&uart1_port, "[uart] init ok\r\n");
#endif

#if usb_debug==1
    /* USB 设备已在 MX_USB_DEVICE_Init 初始化(必须先于 debug_init),
       这里绑定双缓冲与回显回调; 等枚举完成后 PC 端打开 COM 口自测 */
    USB_Init(Debug_UsbRxCallback);
    UART_Port_Printf(&uart1_port, "[usb] init ok, echo on: send bytes on COM port\r\n");
#endif

#if vofa_debug==1
    Vofa_Init(&vofa, &uart1_port);            /* 接管 USART1 接收(与 uart_debug 互斥) */
    PID_Init(&s_vofa_pid, 1.0f, 0.0f, 0.0f, 1000.0f, 0.0f, 0.001f);
    Vofa_BindSpeedPid(&vofa, &s_vofa_pid, &s_vofa_speed_target, &s_vofa_pid.MaxOut);
    UART_Port_Printf(&uart1_port, "[vofa] init ok, try 'Spe=10!'\r\n");
#endif

#if stepmotor_debug==1
    StepMotor_Init(ZDT_TEST_MOTOR, ZDT_TEST_ADDR, SM_TYPE_18DEG, ZDT_MICROSTEP);
    StepMotor_Enable(ZDT_TEST_MOTOR, true);       /* 使能, 等待电机上电就绪 (StepMotor_Run 统一由 MotorCtrlTask 3ms 调度) */
    s_step_state = ST_IDLE;
    s_step_tick  = HAL_GetTick();
    UART_Port_Printf(&uart1_port, "[step] motor %d enable cmd sent\r\n", ZDT_TEST_ADDR);
#endif

#if dji_motor_debug==1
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
#endif

#if dji_vofa_debug==1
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
#endif

#if servo_debug==1
    /* TIM1 CH1~CH3 PWM 启动(debug_init 在 MX_TIM1_Init 之后调用, 时序满足) */
    Servo_Init();
    s_sv_state = SV_ST_START;
    s_sv_tick  = HAL_GetTick();
    s_sv_steps = 0;
    s_sv_err   = 0;
    UART_Port_Printf(&uart1_port, "[servo] init ok, 0~270 sweep test start\r\n");
#endif

#if grip_debug==1
    /* 夹爪机构(TIM1 两路舵机): Grip_Init 内含 Servo_Init + 上电姿态
       (Z 抬起到安全位 + 夹爪张开), debug_init 在 MX_TIM1_Init 之后调用, 时序满足 */
    Grip_Init();
    s_gt_state = GT_INIT;
    s_gt_tick  = HAL_GetTick();
    s_gt_sent  = 0U;
    s_gt_steps = 0U;
    s_gt_err   = 0U;
    UART_Port_Printf(&uart1_port,
                     "[grip] init ok: z=ch%u jaw=ch%u | test: Z down/up + jaw open/close(100%%->0%%) + clamp\r\n",
                     (unsigned)(GRIP_Z_SERVO_CH + 1U), (unsigned)(GRIP_JAW_SERVO_CH + 1U));
#endif

#if storage_debug==1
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
#endif

#if tray_debug==1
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
#endif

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
                     (long)MS_XY_X_MAX, (long)(FMT_Abs(FMT_ToCenti(MS_XY_X_MAX) % 100L) / 10L),
                     (long)MS_XY_Y_MAX, (long)(FMT_Abs(FMT_ToCenti(MS_XY_Y_MAX) % 100L) / 10L));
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

#if uart_debug==1
    {
        static uint32_t s_last = 0;
        if (now - s_last >= 1000U)
        {
            s_last = now;
            /* irq_count 每秒应 +1000 左右, 否则 TIM7 中断有问题 */
            UART_Port_Printf(&uart1_port,
                             "[uart] ok | tx=%lu rx=%lu err=%lu | tick_ms=%lu\r\n",
                             (unsigned long)uart1_port.stats.tx_count,
                             (unsigned long)uart1_port.stats.rx_count,
                             (unsigned long)(uart1_port.stats.rx_error + uart1_port.stats.err_count),
                             (unsigned long)TIM_Timer_GetIrqCount(&tim7_timer));
        }
    }
#endif

#if can_debug==1
    {
        static uint8_t s_counter = 0;
        static uint32_t s_last = 0;
        uint8_t frame[8];
        if (now - s_last >= 1000U)
        {
            s_last = now;
            s_counter++;
            for (uint8_t i = 0; i < 8U; i++) { frame[i] = s_counter; }
            if (CAN_Bus_Send(&can1_bus, 0x123U, frame, 8U) != 0U)
            {
                UART_Port_Printf(&uart1_port, "[can] [FAIL] tx failed (bus off? mail full?)\r\n");
            }
            /* 无负载时 bus_error 会涨: CAN 需要 120R 终端电阻或至少一个节点 */
            /* free: 空邮箱数 —— 持续 0 且 txerr 暴涨 = 发不出去(无 ACK);
               free 正常且 tx 持续涨 = 发成功, rx=0 则问题在接收侧 */
            UART_Port_Printf(&uart1_port,
                             "[can] tx=%lu rx=%lu txerr=%lu buserr=%lu free=%lu esr=0x%08lX | last: id=0x%03X dlc=%u [%02X %02X %02X %02X]\r\n",
                             (unsigned long)can1_bus.stats.tx_count,
                             (unsigned long)can1_bus.stats.rx_count,
                             (unsigned long)can1_bus.stats.tx_error,
                             (unsigned long)can1_bus.stats.bus_error,
                             (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(can1_bus.hcan),
                             (unsigned long)can1_bus.hcan->Instance->ESR,
                             s_can_rx.id, s_can_rx.dlc,
                             s_can_rx.data[0], s_can_rx.data[1], s_can_rx.data[2], s_can_rx.data[3]);
        }
    }
#endif

#if usb_debug==1
    {
        static uint32_t s_last = 0;
        if (now - s_last >= 1000U)
        {
            s_last = now;
            /* 发送自检: PC 端 COM 口应每秒收到一帧 hello;
               未枚举/上一帧未发完 → BUSY/FAIL, 只计 tx_error 不阻塞 */
            (void)USB_Transmit_Data((uint8_t *)"hello world\n", 12U);
            UART_Port_Printf(&uart1_port,
                             "[usb] tx=%lu rx=%lu err=%lu drop=%lu | tick_ms=%lu\r\n",
                             (unsigned long)usb0.stats.tx_count,
                             (unsigned long)usb0.stats.rx_count,
                             (unsigned long)usb0.stats.tx_error,
                             (unsigned long)usb0.stats.rx_drop,
                             (unsigned long)TIM_Timer_GetIrqCount(&tim7_timer));
        }
    }
#endif

#if vofa_debug==1
    {
        static uint32_t s_last = 0;
        if (now - s_last >= 50U) /* 20Hz 波形, 与 VOFA_TX_PERIOD_MS 一致 */
        {
            s_last = now;
            float wave = (float)(TIM_Timer_GetIrqCount(&tim7_timer) % 1000U); /* 锯齿波 0~999 */
            float ch[4] = {wave, s_vofa_speed_target, s_vofa_pid.Kp, s_vofa_pid.Output};
            Vofa_SendFloats(&vofa, ch, 4);                /* VOFA+ 设成 justfloat 接收 */
        }
    }
#endif

#if stepmotor_debug==1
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
#endif

#if dji_motor_debug==1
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

                long tgt_d = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "\r\n[dji][PASS] CAN feedback 0x%03X received! (enc=%u spd=%d rpm cur=%d mA)\r\n"
                                 "[dji][INFO] Origin established (0.0 deg). Starting 1s/60deg test (6 steps x 60deg = 360deg)\r\n"
                                 "[dji][STEP] >>> FWD Step 1/%u: target=%ld.%ld deg\r\n",
                                 0x200U + DJ_TEST_ID,
                                 (unsigned)DJ_TEST_MOTOR->angle, (int)DJ_TEST_MOTOR->speed, (int)DJ_TEST_MOTOR->current,
                                 (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, DJ_Abs(tgt_d % 10L));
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
                long trk_act = DJ_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", DJ_Abs(trk_tgt / 10L), DJ_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", DJ_Abs(trk_act / 10L), DJ_Abs(trk_act % 10L),
                                 (int)DJ_TEST_MOTOR->speed,
                                 (int)DJ_TEST_MOTOR->setCurrent,
                                 (unsigned)s_dji_step);
            }
#else
            /* 纯文本模式: 每 200ms 实时输出闭环状态追踪(方便观察电流和编码器跳动) */
            if (now - s_dji_track_tick >= 200U)
            {
                s_dji_track_tick = now;
                long trk_act = DJ_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = DJ_ToDeci(s_dji_target_angle);
                long trk_err = DJ_ToDeci(DJ_TEST_MOTOR->total_angle - s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "[dji][RUN] FWD %u/%u | tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld) | cur_cmd=%d mA spd=%d enc=%u | norx=%u run_cnt=%lu\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 trk_tgt / 10L, DJ_Abs(trk_tgt % 10L),
                                 trk_act / 10L, DJ_Abs(trk_act % 10L),
                                 (trk_err < 0L) ? "-" : "+", DJ_Abs(trk_err / 10L), DJ_Abs(trk_err % 10L),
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
                long tgt_d      = DJ_ToDeci(s_dji_target_angle);
                long act_d      = DJ_ToDeci(act_angle);
                long err_d      = DJ_ToDeci(err);

                UART_Port_Printf(&uart1_port,
                                 "[dji][STEP] <<< FWD Step %u/%u done: tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld deg) spd=%d rpm cur=%d mA\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, DJ_Abs(tgt_d % 10L),
                                 act_d / 10L, DJ_Abs(act_d % 10L),
                                 (err_d < 0L) ? "-" : "+", DJ_Abs(err_d / 10L), DJ_Abs(err_d % 10L),
                                 (int)DJ_TEST_MOTOR->speed, (int)DJ_TEST_MOTOR->current);

                s_dji_step++;
                if (s_dji_step <= DJ_TEST_STEPS_PER_REV)
                {
                    s_dji_target_angle = (float)s_dji_step * DJ_TEST_STEP_DEG;
                    DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                    s_dji_tick = now;

                    long nxt_d = DJ_ToDeci(s_dji_target_angle);
                    UART_Port_Printf(&uart1_port,
                                     "[dji][STEP] >>> FWD Step %u/%u: target=%ld.%ld deg\r\n",
                                     (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                     nxt_d / 10L, DJ_Abs(nxt_d % 10L));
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
                    long nxt_d = DJ_ToDeci(s_dji_target_angle);
                    UART_Port_Printf(&uart1_port,
                                     "[dji][STEP] >>> Continue Step: target=%ld.%ld deg\r\n",
                                     nxt_d / 10L, DJ_Abs(nxt_d % 10L));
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
                long trk_act = DJ_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", DJ_Abs(trk_tgt / 10L), DJ_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", DJ_Abs(trk_act / 10L), DJ_Abs(trk_act % 10L),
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

                long tgt_d = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "[dji][STEP] >>> REV Step %u/%u: target=%ld.%ld deg\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, DJ_Abs(tgt_d % 10L));
            }
            break;

        case DJ_ST_STEP_REV:
#if (DJ_TEST_FIREWATER_PLOT == 1)
            /* 50ms 周期向 VOFA+ FireWater 引擎输出 5 通道曲线数据 */
            if (now - s_dji_track_tick >= 50U)
            {
                s_dji_track_tick = now;
                long trk_act = DJ_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", DJ_Abs(trk_tgt / 10L), DJ_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", DJ_Abs(trk_act / 10L), DJ_Abs(trk_act % 10L),
                                 (int)DJ_TEST_MOTOR->speed,
                                 (int)DJ_TEST_MOTOR->setCurrent,
                                 (unsigned)s_dji_step);
            }
#else
            /* 每 200ms 实时输出闭环状态追踪 */
            if (now - s_dji_track_tick >= 200U)
            {
                s_dji_track_tick = now;
                long trk_act = DJ_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = DJ_ToDeci(s_dji_target_angle);
                long trk_err = DJ_ToDeci(DJ_TEST_MOTOR->total_angle - s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "[dji][RUN] REV %u/%u | tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld) | cur_cmd=%d mA spd=%d enc=%u | norx=%u run_cnt=%lu\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 trk_tgt / 10L, DJ_Abs(trk_tgt % 10L),
                                 trk_act / 10L, DJ_Abs(trk_act % 10L),
                                 (trk_err < 0L) ? "-" : "+", DJ_Abs(trk_err / 10L), DJ_Abs(trk_err % 10L),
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
                long tgt_d      = DJ_ToDeci(s_dji_target_angle);
                long act_d      = DJ_ToDeci(act_angle);
                long err_d      = DJ_ToDeci(err);

                UART_Port_Printf(&uart1_port,
                                 "[dji][STEP] <<< REV Step %u/%u done: tgt=%ld.%ld act=%ld.%ld (err=%s%ld.%ld deg) spd=%d rpm cur=%d mA\r\n",
                                 (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, DJ_Abs(tgt_d % 10L),
                                 act_d / 10L, DJ_Abs(act_d % 10L),
                                 (err_d < 0L) ? "-" : "+", DJ_Abs(err_d / 10L), DJ_Abs(err_d % 10L),
                                 (int)DJ_TEST_MOTOR->speed, (int)DJ_TEST_MOTOR->current);

                if (s_dji_step > 0U)
                {
                    s_dji_step--;
                    s_dji_target_angle = (float)s_dji_step * DJ_TEST_STEP_DEG;
                    DJ_SetAngle(DJ_TEST_MOTOR, s_dji_target_angle, DJ_TEST_SPEED_LIMIT);
                    s_dji_tick = now;

                    long nxt_d = DJ_ToDeci(s_dji_target_angle);
                    UART_Port_Printf(&uart1_port,
                                     "[dji][STEP] >>> REV Step %u/%u: target=%ld.%ld deg\r\n",
                                     (unsigned)s_dji_step, (unsigned)DJ_TEST_STEPS_PER_REV,
                                     nxt_d / 10L, DJ_Abs(nxt_d % 10L));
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
                long trk_act = DJ_ToDeci(DJ_TEST_MOTOR->total_angle);
                long trk_tgt = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port, "%s%ld.%ld,%s%ld.%ld,%d,%d,%u\r\n",
                                 (trk_tgt < 0L) ? "-" : "", DJ_Abs(trk_tgt / 10L), DJ_Abs(trk_tgt % 10L),
                                 (trk_act < 0L) ? "-" : "", DJ_Abs(trk_act / 10L), DJ_Abs(trk_act % 10L),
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

                long tgt_d = DJ_ToDeci(s_dji_target_angle);
                UART_Port_Printf(&uart1_port,
                                 "\r\n[dji][INFO] === Round %lu Start ===\r\n"
                                 "[dji][STEP] >>> FWD Step 1/%u: target=%ld.%ld deg\r\n",
                                 (unsigned long)(s_dji_rounds + 1U),
                                 (unsigned)DJ_TEST_STEPS_PER_REV,
                                 tgt_d / 10L, DJ_Abs(tgt_d % 10L));
            }
            break;

        default:
            s_dji_state = DJ_ST_WAIT_FB;
            break;
    }
#endif

#if dji_vofa_debug==1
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
#endif

#if servo_debug==1
    /* 舵机 0~270° 扫描: 上扫 -> 下扫 -> 越界钳位核对 -> 汇总, 循环往复。
       判据: 每步回读 CCR 折算脉宽, 与期望差 >20µs 当场 [FAIL]; 轮末 [PASS]/[FAIL] */
    // switch (s_sv_state)
    // {
    //     case SV_ST_START:
    //         Debug_ServoSetAndCheck(0);
    //         s_sv_state = SV_ST_UP;
    //         s_sv_tick  = now;
    //         UART_Port_Printf(&uart1_port, "[servo] sweep up 0 -> %d, step %d deg\r\n",
    //                          SERVO_ANGLE_270_MAX, SERVO_TEST_STEP_DEG);
    //         break;

    //     case SV_ST_UP:
    //         if (now - s_sv_tick >= SERVO_TEST_STEP_MS)
    //         {
    //             s_sv_tick  = now;
    //             s_sv_angle = (int16_t)(s_sv_angle + SERVO_TEST_STEP_DEG);
    //             if (s_sv_angle >= SERVO_ANGLE_270_MAX)
    //             {
    //                 s_sv_angle = SERVO_ANGLE_270_MAX;
    //                 Debug_ServoSetAndCheck(s_sv_angle);
    //                 s_sv_state = SV_ST_DOWN;
    //                 UART_Port_Printf(&uart1_port, "[servo] top reached, sweep down\r\n");
    //             }
    //             else
    //             {
    //                 Debug_ServoSetAndCheck(s_sv_angle);
    //             }
    //         }
    //         break;

    //     case SV_ST_DOWN:
    //         if (now - s_sv_tick >= SERVO_TEST_STEP_MS)
    //         {
    //             s_sv_tick  = now;
    //             s_sv_angle = (int16_t)(s_sv_angle - SERVO_TEST_STEP_DEG);
    //             if (s_sv_angle <= 0)
    //             {
    //                 s_sv_angle = 0;
    //                 Debug_ServoSetAndCheck(s_sv_angle);
    //                 s_sv_state = SV_ST_CLAMP_LO;
    //                 s_sv_tick  = now;
    //                 UART_Port_Printf(&uart1_port, "[servo] bottom reached, clamp checks\r\n");
    //             }
    //             else
    //             {
    //                 Debug_ServoSetAndCheck(s_sv_angle);
    //             }
    //         }
    //         break;

    //     case SV_ST_CLAMP_LO:
    //         if (now - s_sv_tick >= 500U)
    //         {
    //             Debug_ServoSetAndCheck(-50); /* 负值应被钳到 0°(500µs) */
    //             s_sv_state = SV_ST_CLAMP_HI;
    //             s_sv_tick  = now;
    //         }
    //         break;

    //     case SV_ST_CLAMP_HI:
    //         if (now - s_sv_tick >= 500U)
    //         {
    //             Debug_ServoSetAndCheck(320); /* 超上限应被钳到 270°(2500µs) */
    //             s_sv_state = SV_ST_REPORT;
    //             s_sv_tick  = now;
    //         }
    //         break;

    //     case SV_ST_REPORT:
    //         if (now - s_sv_tick >= 500U)
    //         {
    //             UART_Port_Printf(&uart1_port,
    //                              "[servo] round done: steps=%lu err=%lu [%s]\r\n",
    //                              (unsigned long)s_sv_steps,
    //                              (unsigned long)s_sv_err,
    //                              (s_sv_err == 0U) ? "PASS" : "FAIL");
    //             s_sv_steps = 0;
    //             s_sv_err   = 0;
    //             s_sv_state = SV_ST_START;
    //             s_sv_tick  = now;
    //         }
    //         break;

    //     default:
    //         s_sv_state = SV_ST_START;
    //         break;
    // }
     Debug_ServoSetAndCheck(0);
#endif

#if tray_debug==1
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
#endif

#if storage_debug==1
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
                         SG_ToDeci(Storage_GetActualAngle()) / 10L,
                         SG_Abs(SG_ToDeci(Storage_GetActualAngle()) % 10L));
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
                ok &= (uint8_t)((SG_Abs(SG_ToDeci(d)) <= SG_ToDeci(0.5f)) ? 1U : 0U);
            }
            /* 真的下发到电机层了: 驱动 setAngle 与模块目标一致,
               且已进角度模式(1=ANGLE_MODE, 见 DJ_MotorMode_e) */
            ok &= (uint8_t)((SG_Abs(SG_ToDeci(STORAGE_MOTOR->setAngle -
                                              Storage_GetTargetAngle())) <= SG_ToDeci(0.5f))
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
            err = SG_Abs(SG_ToDeci(Storage_GetAngleError()));
            ok &= (uint8_t)((err <= SG_ToDeci(STORAGE_ARRIVE_DEG)) ? 1U : 0U);

            /* 3) 路径核对: 实际转动量 vs 最短路径理论量。
                  就近选点生效时 |Δ| <= 180°; 超过说明白转了一圈 */
            moved = SG_Abs(SG_ToDeci(Storage_GetActualAngle() - s_sg_ang0));
            want  = SG_Abs(SG_ToDeci(Storage_SlotToAngle(s_sg_slot) - s_sg_ang0));
            while (want > SG_ToDeci(180.0f)) { want -= SG_ToDeci(360.0f); want = SG_Abs(want); }
            ok &= (uint8_t)((moved <= SG_ToDeci(190.0f)) ? 1U : 0U); /* 留 10° 余量 */
            ok &= (uint8_t)((SG_Abs(moved - want) <= SG_ToDeci(15.0f)) ? 1U : 0U);

            UART_Port_Printf(&uart1_port,
                             "[storage] slot %u: ang=%ld.%ld err=%ld.%ld moved=%ld.%ld want=%ld.%ld (shortest)\r\n",
                             (unsigned)s_sg_slot,
                             SG_ToDeci(Storage_GetActualAngle()) / 10L,
                             SG_Abs(SG_ToDeci(Storage_GetActualAngle()) % 10L),
                             err / 10L, SG_Abs(err % 10L),
                             moved / 10L, SG_Abs(moved % 10L),
                             want / 10L, SG_Abs(want % 10L));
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
            ok &= (uint8_t)((SG_Abs(SG_ToDeci(Storage_GetActualAngle())) <= SG_ToDeci(2.0f))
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
            ok &= (uint8_t)((SG_Abs(SG_ToDeci(Storage_GetActualAngle() - a0)) <= SG_ToDeci(2.0f))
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
#endif

#if grip_debug==1
    /* ---- 第10层 grip_debug: 夹爪机构(双舵机)测试状态机 ----
       每步两拍: 下发后立刻核对(回报角度/该通道脉宽/忙碌标志) ->
       等动作时长走完 -> 到位核对(角度 + 脉宽 + 终态), 轮末汇总 [PASS]/[FAIL] */
    switch (s_gt_state)
    {
    case GT_INIT:
        if (!s_gt_sent)
        {
            s_gt_sent = 1U;
            Grip_Open();  /* 每轮起点摆回已知姿态: 夹爪张开 + Z 抬起 */
            Grip_ZUp();
            s_gt_tick = now;
            break;
        }
        if (Grip_IsBusy() && (now - s_gt_tick < GRIP_TEST_TO_MS))
        {
            break; /* 等姿态到位(上一轮停在 0% 闭合 + Z 270°) */
        }
        UART_Port_Printf(&uart1_port,
                         "[grip] round start: Z -> %u deg, jaw open -> 100%%/0%% close, clamp checks\r\n",
                         (unsigned)GRIP_Z_DOWN_DEG);
        s_gt_sent  = 0U;
        s_gt_state = GT_Z_DOWN;
        s_gt_tick  = now;
        break;

    case GT_Z_DOWN:
        if (!s_gt_sent)
        {
            uint8_t ok = 1U;
            s_gt_sent = 1U;
            Grip_ZDown();
            ok &= (uint8_t)((Grip_GetZAngle() == GRIP_Z_DOWN_DEG) ? 1U : 0U);
            ok &= Debug_GripPulseOk("Z down", GRIP_Z_SERVO_CH, GRIP_Z_DOWN_DEG);
            ok &= (uint8_t)Grip_ZIsBusy();
            GripTest_Report("Z down: cmd angle+pulse+busy", ok);
            s_gt_tick = now;
            break;
        }
        if (Grip_ZIsBusy())
        {
            if (now - s_gt_tick >= GRIP_TEST_TO_MS) /* 动作时长估算偏差过大或舵机没动 */
            {
                GripTest_Report("Z down: settled(timeout)", 0U);
                s_gt_sent  = 0U;
                s_gt_state = GT_Z_UP;
            }
            break;
        }
        GripTest_Report("Z down: settled",
                        Debug_GripPulseOk("Z down settled", GRIP_Z_SERVO_CH, GRIP_Z_DOWN_DEG));
        s_gt_sent  = 0U;
        s_gt_state = GT_Z_UP;
        break;

    case GT_Z_UP:
        if (!s_gt_sent)
        {
            uint8_t ok = 1U;
            s_gt_sent = 1U;
            Grip_ZUp();
            ok &= (uint8_t)((Grip_GetZAngle() == GRIP_Z_UP_DEG) ? 1U : 0U);
            ok &= Debug_GripPulseOk("Z up", GRIP_Z_SERVO_CH, GRIP_Z_UP_DEG);
            ok &= (uint8_t)Grip_ZIsBusy();
            GripTest_Report("Z up: cmd angle+pulse+busy", ok);
            s_gt_tick = now;
            break;
        }
        if (Grip_ZIsBusy())
        {
            if (now - s_gt_tick >= GRIP_TEST_TO_MS)
            {
                GripTest_Report("Z up: settled(timeout)", 0U);
                s_gt_sent  = 0U;
                s_gt_state = GT_JAW_OPEN;
            }
            break;
        }
        GripTest_Report("Z up: settled",
                        Debug_GripPulseOk("Z up settled", GRIP_Z_SERVO_CH, GRIP_Z_UP_DEG));
        s_gt_sent  = 0U;
        s_gt_state = GT_JAW_OPEN;
        break;

    case GT_JAW_OPEN:
        if (!s_gt_sent)
        {
            uint8_t ok = 1U;
            s_gt_sent = 1U;
            Grip_Open();
            ok &= (uint8_t)((Grip_GetJawAngle() == GRIP_JAW_OPEN_DEG) ? 1U : 0U);
            ok &= (uint8_t)((Grip_GetJawState() == GRIP_JAW_OPENING) ? 1U : 0U);
            ok &= Debug_GripPulseOk("jaw open", GRIP_JAW_SERVO_CH, GRIP_JAW_OPEN_DEG);
            ok &= (uint8_t)Grip_JawIsBusy();
            GripTest_Report("jaw open: cmd angle+state+pulse+busy", ok);
            s_gt_tick = now;
            break;
        }
        if (Grip_JawIsBusy())
        {
            if (now - s_gt_tick >= GRIP_TEST_TO_MS)
            {
                GripTest_Report("jaw open: settled(timeout)", 0U);
                s_gt_sent  = 0U;
                s_gt_state = GT_JAW_CLOSE_MAX;
            }
            break;
        }
        GripTest_Report("jaw open: settled(state+pulse)",
                        (uint8_t)(((Grip_GetJawState() == GRIP_JAW_OPEN) ? 1U : 0U) &
                                  Debug_GripPulseOk("jaw open settled", GRIP_JAW_SERVO_CH,
                                                    GRIP_JAW_OPEN_DEG)));
        s_gt_sent  = 0U;
        s_gt_state = GT_JAW_CLOSE_MAX;
        break;

    case GT_JAW_CLOSE_MAX:
        if (!s_gt_sent)
        {
            uint8_t ok = 1U;
            s_gt_sent = 1U;
            Grip_Close(100U); /* 100% 力度 = 全闭角(GRIP_JAW_CLOSE_DEG) */
            ok &= (uint8_t)((Grip_GetJawAngle() == GRIP_JAW_CLOSE_DEG) ? 1U : 0U);
            ok &= (uint8_t)((Grip_GetJawState() == GRIP_JAW_CLOSING) ? 1U : 0U);
            ok &= Debug_GripPulseOk("jaw close 100%", GRIP_JAW_SERVO_CH, GRIP_JAW_CLOSE_DEG);
            ok &= (uint8_t)Grip_JawIsBusy();
            GripTest_Report("jaw close 100%: cmd angle+state+pulse+busy", ok);
            s_gt_tick = now;
            break;
        }
        if (Grip_JawIsBusy())
        {
            if (now - s_gt_tick >= GRIP_TEST_TO_MS)
            {
                GripTest_Report("jaw close 100%: settled(timeout)", 0U);
                s_gt_sent  = 0U;
                s_gt_state = GT_JAW_CLOSE_MIN;
            }
            break;
        }
        /* 力度 >0 的闭合到位按开环口径报"夹住"(HELD) */
        GripTest_Report("jaw close 100%: settled(state+pulse)",
                        (uint8_t)(((Grip_GetJawState() == GRIP_JAW_HELD) ? 1U : 0U) &
                                  Debug_GripPulseOk("jaw close 100% settled", GRIP_JAW_SERVO_CH,
                                                    GRIP_JAW_CLOSE_DEG)));
        s_gt_sent  = 0U;
        s_gt_state = GT_JAW_CLOSE_MIN;
        break;

    case GT_JAW_CLOSE_MIN:
        if (!s_gt_sent)
        {
            uint8_t  ok  = 1U;
            uint16_t exp = Grip_CloseAngle(0U); /* 闭合固定为 0° */
            s_gt_sent = 1U;
            Grip_Close(0U);
            ok &= (uint8_t)((exp == GRIP_JAW_CLOSE_DEG) ? 1U : 0U); /* 闭合固定为 0° */
            ok &= (uint8_t)((Grip_GetJawAngle() == exp) ? 1U : 0U);
            ok &= (uint8_t)((Grip_GetJawState() == GRIP_JAW_CLOSING) ? 1U : 0U);
            ok &= Debug_GripPulseOk("jaw close 0%", GRIP_JAW_SERVO_CH, exp);
            ok &= (uint8_t)Grip_JawIsBusy();
            GripTest_Report("jaw close 0%: cmd angle+state+pulse+busy", ok);
            s_gt_tick = now;
            break;
        }
        if (Grip_JawIsBusy())
        {
            if (now - s_gt_tick >= GRIP_TEST_TO_MS)
            {
                GripTest_Report("jaw close 0%: settled(timeout)", 0U);
                s_gt_sent  = 0U;
                s_gt_state = GT_CLAMP;
            }
            break;
        }
        /* 力度 =0 的闭合到位报"合上"(CLOSED, 未夹持) */
        GripTest_Report("jaw close 0%: settled(state+pulse)",
                        (uint8_t)(((Grip_GetJawState() == GRIP_JAW_CLOSED) ? 1U : 0U) &
                                  Debug_GripPulseOk("jaw close 0% settled", GRIP_JAW_SERVO_CH,
                                                    Grip_CloseAngle(0U))));
        s_gt_sent  = 0U;
        s_gt_state = GT_CLAMP;
        break;

    case GT_CLAMP:
        if (!s_gt_sent)
        {
            Grip_Result_e rz;
            Grip_Result_e rc;
            uint8_t ok = 1U;

            s_gt_sent = 1U;
            rz = Grip_MoveZ(300U);  /* 超上限 -> 钳到 270° */
            rc = Grip_Close(150U);  /* 力度 >100% -> 拒绝, 保持上一步输出 */
            ok &= (uint8_t)((rz == GRIP_OK) ? 1U : 0U);
            ok &= (uint8_t)((Grip_GetZAngle() == SERVO_ANGLE_270_MAX) ? 1U : 0U);
            ok &= Debug_GripPulseOk("Z clamp 300->270", GRIP_Z_SERVO_CH, SERVO_ANGLE_270_MAX);
            ok &= (uint8_t)((rc == GRIP_ERR_PARAM) ? 1U : 0U);
            ok &= (uint8_t)((Grip_GetJawAngle() == Grip_CloseAngle(0U)) ? 1U : 0U);
            GripTest_Report("Z clamp 300->270 + force>100 rejected", ok);
            s_gt_tick = now;
            break;
        }
        if (Grip_IsBusy()) /* 等 Z 轴 300->270 这一步走完再收轮 */
        {
            if (now - s_gt_tick >= GRIP_TEST_TO_MS)
            {
                s_gt_sent  = 0U;
                s_gt_state = GT_REPORT;
            }
            break;
        }
        s_gt_sent  = 0U;
        s_gt_state = GT_REPORT;
        break;

    case GT_REPORT:
        if (now - s_gt_tick >= GRIP_TEST_GAP_MS)
        {
            UART_Port_Printf(&uart1_port, "[grip] round done: steps=%lu err=%lu [%s]\r\n",
                             (unsigned long)s_gt_steps, (unsigned long)s_gt_err,
                             (s_gt_err == 0U) ? "PASS" : "FAIL");
            s_gt_steps = 0U;
            s_gt_err   = 0U;
            s_gt_sent  = 0U;
            s_gt_state = GT_INIT;
            s_gt_tick  = now;
        }
        break;

    default:
        s_gt_state = GT_INIT;
        break;
    }
#endif

#if motion_debug==1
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
                             MT_ToUm(s_mt_exp_x), MT_ToUm(s_mt_exp_y),
                             MT_ToUm(cx), MT_ToUm(cy),
                             MT_ToUm(ax), MT_ToUm(ay),
                             (long)StepMotor_ZDT[0].curPulse,
                             (long)StepMotor_ZDT[1].curPulse,
                             (unsigned long)s_mt_pass, (unsigned long)s_mt_fail);
        }
    }
#endif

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
                    (long)MS_XY_X_MAX, (long)(FMT_Abs(FMT_ToCenti(MS_XY_X_MAX) % 100L) / 10L),
                    (long)MS_XY_Y_MAX, (long)(FMT_Abs(FMT_ToCenti(MS_XY_Y_MAX) % 100L) / 10L));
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
                long cx = FMT_ToCenti(act_x);
                long cy = FMT_ToCenti(act_y);
                UART_Port_Printf(&uart1_port,
                    "[full_motion] [PASS] Step 2/12: XY arrived at max, act=(%ld.%02ld, %ld.%02ld) mm\r\n",
                    cx / 100L, FMT_Abs(cx % 100L),
                    cy / 100L, FMT_Abs(cy % 100L));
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
                long cx = FMT_ToCenti(act_x);
                long cy = FMT_ToCenti(act_y);
                UART_Port_Printf(&uart1_port,
                    "[full_motion] [PASS] Step 7/12: XY at origin, act=(%ld.%02ld, %ld.%02ld) mm\r\n",
                    cx / 100L, FMT_Abs(cx % 100L),
                    cy / 100L, FMT_Abs(cy % 100L));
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
                    long dt = FMT_ToCenti(tgt);
                    UART_Port_Printf(&uart1_port,
                        "[full_motion] Step 8/12: Storage rotating to slot %u (target %ld.%02ld deg)...\r\n",
                        (unsigned)s_fmt_slot, dt / 100L, FMT_Abs(dt % 100L));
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
                long da = FMT_ToCenti(act_ang);
                UART_Port_Printf(&uart1_port,
                    "[full_motion] [PASS] Step 8/12: Storage at slot %u, angle=%ld.%02ld deg\r\n",
                    (unsigned)s_fmt_slot, da / 100L, FMT_Abs(da % 100L));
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
