# IntelligentSorting 智能分拣控制系统固件

基于 **STM32F407VET6** 与 **FreeRTOS** 实时操作系统的高精度多轴智能分拣控制系统固件。负责控制 CoreXY 双轴联动插补平台、Z 轴垂直升降、夹爪开合夹持、旋转托盘及 6 分区旋转储物盘，并与工控上位机通过 USB CDC 虚拟串口进行 32 字节定长全双工二进制协议通信。

---

## 目录
- [1. 系统架构与硬件资源分配](#1-系统架构与硬件资源分配)
- [2. RTOS 任务划分与数据流拓扑](#2-rtos-任务划分与数据流拓扑)
- [3. 软件工程目录结构](#3-软件工程目录结构)
- [4. 上位机通讯协议说明](#4-上位机通讯协议说明)
- [5. 调试自检体系 (14 层 Debug 架构)](#5-调试自检体系-14-层-debug-架构)
- [6. 编译与烧录指南](#6-编译与烧录指南)
- [7. 机构标定与参数微调](#7-机构标定与参数微调)

---

## 1. 系统架构与硬件资源分配

### 1.1 主控芯片与时钟
- **MCU**: STM32F407VET6 (ARM Cortex-M4F, 硬件单精度 FPU, 168MHz / 72MHz)
- **操作系统**: FreeRTOS V10.3.1 (CMSIS-RTOS V2 API 封装)
- **指示灯**: 板载心跳 LED 连接至 `PH10` (高电平点亮, 1ms 中断每秒自动翻转闪烁)

### 1.2 机构与外设分配总览

| 机构名称 | 驱动单元 / 通讯接口 | 硬件引脚 | 自由度 / 运动形式 | 工作行程 / 范围 | 关键状态定义 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **XY 双轴运动平台** | 2× 张大头闭环步进 (ZDT X42/Y42) | CAN1 (PD0/PD1), 地址 1 & 2 | 平面 2 自由度 (CoreXY 拓扑) | X: 0 ~ 143.0 mm<br>Y: 0 ~ 195.0 mm | 原点 (0, 0)<br>放置区 (0, 40.0) |
| **夹爪 Z 轴升降** | 模拟伺服舵机 (0~180°) | **TIM1_CH1 (PE9)**, 50Hz PWM | 垂直单自由度升降 | 0° ~ 180° | 抬起安全位 0°<br>下潜抓取位 180° |
| **夹爪开合夹持** | 模拟伺服舵机 (0~270°) | **TIM1_CH2 (PE11)**, 50Hz PWM | 爪部单自由度开合 | 0° ~ 270° | 完全张开 270°<br>全闭夹持 0° (力度在线换算) |
| **旋转托盘** | 模拟伺服舵机 (0~270°) | **TIM1_CH3 (PE13)**, 50Hz PWM | 水平单自由度回转 | 0° ~ 270° | 原点 0° |
| **旋转储物盘** | 大疆 DJI M3508 + 19:1 减速机 | CAN1 (0x200 电流 / 0x201 反馈) | 360° 无限旋转 (6 分区) | 6 槽位 (每格 60°) | 槽位 0~5 对应 0°, 60°, 120°, 180°, 240°, 300° |
| **上位机通信** | USB CDC 虚拟串口 (Full Speed) | PA11 (DM), PA12 (DP) | 32 字节定长全双工 | 上行状态上报 / 下行控制指令 | 详见 `HOST_COMM_GUIDE.md` |
| **调试输出** | USART1 (115200 8N1) | PA9 (TX), PA10 (RX) | 异步串口通讯 | 日志打印、自检结果输出、VOFA+ 波形调参 | - |

---

## 2. RTOS 任务划分与数据流拓扑

系统采用 FreeRTOS 实时多任务架构，严格进行执行频率与优先级的解耦，确保运动控制的高实时性与业务逻辑的解耦隔离。

```
              [ 上位机 PC (USB CDC) ]
                         │
                   (中断接收入队)
                         ▼
┌─────────────────────────────────────────────────────────────┐
│ defaultTask (Priority: osPriorityAboveNormal, 周期: 5ms)     │
│  ├─ HostComm_Poll(): 消费命令队列, 解析校验, 状态封装与上报     │
│  └─ App_Poll(): 智能分拣业务状态机 (INIT->IDLE->MOVE->GRIP)    │
└───────────────────────┬─────────────────────────────────────┘
                        │ API 跨任务下发规划
                        ▼
┌─────────────────────────────────────────────────────────────┐
│ motorCtrlTask (Priority: osPriorityRealtime, 周期: 1ms)      │
│  ├─ MotionSys_XY_Tick(): CoreXY 梯形/S曲线前瞻插补规划 (1ms)   │
│  ├─ DJ_MotorRun(): 大疆 3508 电机位置/速度串级闭环控制 (3ms)     │
│  └─ StepMotor_Run(): 步进电机 QPos 流式位置帧下发 (3ms)       │
└───────────────────────┬─────────────────────────────────────┘
                        │
                  CAN 软件发送队列
                        ▼
┌─────────────────────────────────────────────────────────────┐
│ TIM7 中断 (1ms) & CAN1_TX_IRQHandler (邮箱腾空中断)            │
│  └─ CAN_Bus_PumpTxQueue(): 推进硬件发送邮箱, 保证发送零阻塞    │
└─────────────────────────────────────────────────────────────┘
```

### 任务配置表
| 任务名称 | 入口函数 | 优先级 | 栈大小 | 执行周期 | 核心职责 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `motorCtrlTask` | `MotorCtrlTask_Entry` | `osPriorityRealtime` (最高) | 512 × 4 B | **1 ms** | CoreXY 梯形插补轨迹解算、DJI 3508 串级 PID、步进电机驱动 |
| `defaultTask` | `AppTask_Entry` | `osPriorityAboveNormal` | 512 × 4 B | **5 ms** | 上位机通信协议栈、整机全流程分拣状态机调度 |
| `telemetryTask` | `TelemetryTask_Entry` | `osPriorityLow` (最低) | 384 × 4 B | 待机 | 后台遥测与空闲日志维护 |

---

## 3. 软件工程目录结构

工程基于分层设计原则，严格遵循 `Driver -> Device -> Module -> APP` 层次调用关系：

```
IntelligentSorting/
├── CMakeLists.txt                      # CMake 统一工程构建脚本 (Ninja 驱动)
├── configure.md                        # 全系统机构电机参数、行程与硬编码配置指南
├── Core/                               # STM32CubeMX 生成的基础硬件初始化与 FreeRTOS 配置
│   ├── Inc/
│   │   ├── main.h                      # 系统运行模式切换 (SYSTEM_RUN_MODE)
│   │   └── FreeRTOSConfig.h            # 操作系统内核参数
│   └── Src/
│       ├── main.c                      # 系统时钟、外设与 RTOS 内核启动
│       └── freertos.c                  # CMSIS-RTOS 任务与同步原语实例化
├── User/                               # 核心业务与控制代码 (用户代码区)
│   ├── APP/                            # 应用层 (状态机、中断接入与调试测试入口)
│   │   ├── app.c / app.h               # 智能分拣顶层业务状态机
│   │   ├── task_it.c / task_it.h       # 定时器 1ms 节拍中断服务分发与板载心跳
│   │   └── debug.c / debug.h           # 14 层分层独立自检体系与自检运行器
│   ├── Module/                         # 机构业务模块层 (包含机构语义与运动学)
│   │   ├── Motion_SYS_XY/              # CoreXY 双轴运动插补与轨迹规划引擎
│   │   ├── Grip/                       # 夹爪双舵机控制 (Z 轴升降 + 开合夹持)
│   │   ├── Tray/                       # 旋转托盘单舵机控制 (0~270°)
│   │   ├── StorageTray/                # 旋转储物盘模块 (DJI 3508 直驱, 6 格 × 60°)
│   │   ├── Communication/              # 上位机通信协议层 (USB CDC 32 字节二进制协议)
│   │   │   ├── host_comm.c / host_comm.h
│   │   │   └── HOST_COMM_GUIDE.md      # 上位机通信协议完整定义指南
│   │   └── MessageCenter/              # 观察者模式发布订阅消息中心 (验证资产)
│   ├── Device/                         # 设备驱动层 (对特定元器件的控制封装)
│   │   ├── DJ_Motor/                   # 大疆 3508 / 2006 无刷减速电机驱动 (串级 PID)
│   │   ├── StepMotor/                  # 张大头闭环步进电机 CAN 控制协议实现
│   │   └── servo/                      # 模拟舵机 PWM 角度映射层
│   └── Middleware/                     # 中间件与底层通用驱动层
│       ├── Algorithm/Controller/       # 控制算法库 (位置式 PID、跟踪微分器 TD)
│       └── Driver/                     # 硬件外设 OOP 驱动封装 (drv_can, drv_pwm, drv_tim, drv_uart)
```

---

## 4. 上位机通讯协议说明

下位机与上位机通过 USB CDC 进行全双工通信，数据帧采用 **32 字节定长二进制帧** 格式：
- **帧头**: `0xAA 0x55`
- **版本**: `0x01`
- **帧类型**: `0x01` (下行控制命令) / `0x81` (上行状态与事件上报)
- **坐标分辨率**: `0.001 mm` (微米级传输，下位机量化对齐至 0.1mm 物理网格)
- **协议完整规范**: 详见 [User/Module/Communication/HOST_COMM_GUIDE.md](User/Module/Communication/HOST_COMM_GUIDE.md)

---

## 5. 调试自检体系 (14 层 Debug 架构)

为了在台架装配和实机调试时能够安全隔离风险，系统在 `User/APP/debug.h` 中设计了 **14 层完全解耦的自检开关**。

### 5.1 运行模式切换
打开 [Core/Inc/main.h](Core/Inc/main.h)，修改 `SYSTEM_RUN_MODE`：
```c
#define SYSTEM_RUN_MODE     SYSTEM_MODE_DEBUG   /* 运行 debug.h 中指定的底层或全程测试 */
#define SYSTEM_RUN_MODE     SYSTEM_MODE_APP     /* 运行正常分拣业务主控模式 (默认) */
```

### 5.2 自检层级速查
在 `User/APP/debug.h` 中一次开启一个测试宏（设为 `1`，其余设为 `0`）：
- `uart_debug`: USART1 串口收发与回显自检
- `can_debug`: CAN1 发送与接收丢包统计自检
- `usb_debug`: USB CDC 虚拟串口收发测试
- `vofa_debug`: VOFA+ 数据引擎曲线输出与实时调参
- `stepmotor_debug`: 闭环步进电机 CAN 单独驱动自检 (电机会动)
- `dji_motor_debug`: DJI 3508 1s 转 60° 往复回零闭环测试 (电机会动)
- `dji_vofa_mode`: 3508 电机位置/速度环在线调参 (1:速度环, 2:位置环)
- `servo_debug`: TIM1 三路舵机 0~270° 扫描与 CCR 脉宽回读核对
- `grip_debug`: 夹爪 Z 轴升降与开合双舵机协同自检
- `storage_debug`: 储物盘 6 格 60° 逐格转位与最短路径核对
- `tray_debug`: 旋转托盘 0~270° 点位自检
- `motion_debug`: CoreXY 双轴联动点到点梯形轨迹精度核对
- `host_debug`: USB CDC 上位机协议收发全自动化回环测试
- `full_motion_debug`: 整机所有机构联动综合寿命测试

---

## 6. 编译与烧录指南

### 6.1 工具链需求
- **编译工具**: `arm-none-eabi-gcc` (推荐 10.3 及以上版本)
- **构建系统**: `CMake` (>= 3.22) + `Ninja`
- **烧录器**: ST-Link V2 / J-Link / DAPLink

### 6.2 编译步骤
```bash
# 生成构建目录
cmake -B build/Debug -G Ninja -DCMAKE_BUILD_TYPE=Debug

# 编译生成固件 (IntelligentSorting.elf / .bin / .hex)
ninja -C build/Debug
```

### 6.3 烧录方法 (以 OpenOCD 为例)
```bash
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
        -c "program build/Debug/IntelligentSorting.elf verify reset exit"
```

---

## 7. 机构标定与参数微调

若实机装配存在零位偏差、反向运动或夹爪松紧度不当，请直接查阅：
👉 **[configure.md](configure.md)** (《智能分拣系统机构电机与运动参数配置指南》)

该文档详细列出了各个执行机构的坐标范围、限位参数、减速比符号以及具体的代码行号索引。

---

*固件维护与重构遵循「零行为变更」原则，确保时序、控制周期、报文协议与外部行为严谨一致。*
