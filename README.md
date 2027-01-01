# E-BAJA — 巴哈赛车电气程序（VCU 主控 + 迪文仪表）

大连理工大学凌魂巴哈车队 · 电气组软件仓库。

本仓库是「按四层嵌入式架构重构后的现有程序」：把原先两个单文件巨石程序
（`2025VCU_最终验证版.c` 2008 行 / `yb26BAHA.c` 994 行）拆解为分层模块化工程。

> **当前状态：Phase-1 结构归位（行为等价搬家）**
> 逻辑未改动，仅按层归位 + 抽出少量纯函数；尚未在 CodeWarrior 中重新编译验证，
> 第一次编译若报错请以编译日志为准修正头文件/链接细节。
> Phase-2 重构清单见文末。

---

## 一、架构：四层 + 调度

```
应用层(SWC)  →  中间件层  →  驱动层  →  HAL 硬件抽象层  →  MC9S08DZ60 芯片
```

| 层 | 职责 | 目录 |
|---|---|---|
| 应用层 SWC | 纯功能实现：制动优先、双路油门校验、启动状态机、驱动仲裁、显示、倒档 | `vcu/app/` `display/app/` |
| 中间件层 | 与硬件无关的信号加工：滤波、标定换算、数值格式化 | `*/middleware/` |
| 驱动层 | 设备驱动 + **全部中断入口**（ISR 只报信，业务在被调度的函数里做） | `*/driver/` |
| HAL 硬件抽象层 | 寄存器初始化配置 + 原始读写（换芯片只改这层） | `*/hal/` |

**三条铁律**
1. 生成代码/自动生成物独立成文件、永不手改（后续 Simulink `ctrl_gen/` 遵循）；
2. 应用层与中间件永不出寄存器名——只调驱动/HAL 接口；
3. ISR 写在驱动层、体内只报信；业务由调度调用。

**调度现状**：RTC 10ms 节拍中断（`driver/drv_rtc.c`）→ 置 `ds_bz`(20ms)/`fs_bz`(100ms)
请求标志 → `app_schedule.c` 的 `App_Schedule_Run()` 超级循环按序调用各步骤，
各 SWC 自行按标志消费。Phase-2 计划改为表驱动调度表。

设计文档（飞书知识库）：
- 「02_软件工程 / 软件架构详解」——分层、信号旅程、中断与 runnable、SIL
- 「02_软件工程 / 软件开发流程」——敏捷流程、开票、分支、Commit、MR、CI

---

## 二、目录结构

```
E-BAJA/
├── README.md                 本文件
├── docs/
│   └── 拆解对照表.md          原函数 → 新文件 对照 + 已知差异 + Phase-2 清单
├── vcu/                      主控程序（64脚 MC9S08DZ60）
│   ├── main.c                入口：HAL 初始化序列 + 调度循环
│   ├── app_schedule.c/.h     调度：超级循环 7 步
│   ├── vcu_api.h             汇总头（统一 include）
│   ├── vcu_config.h          参数宏 / 调试开关
│   ├── vcu_globals.c/.h      全局变量 + 标定表（段属性保持原样）
│   ├── hal/                  hal_system / hal_timer / hal_adc / hal_sci / hal_pwm / hal_can / hal_gpio
│   ├── driver/               drv_adc / drv_pwm / drv_rtc / drv_uart_imu / drv_can
│   ├── middleware/           mid_filter（滤波） / mid_convert（换算）
│   └── app/                  swc_throttle / swc_brake / swc_brake_latch /
│                             swc_start_safety / swc_drive / swc_display / swc_reverse
├── display/                  仪表程序（32脚 MC9S08DZ60 → 迪文 T5UIC2 串口屏）
│   ├── main.c
│   ├── app_schedule.c/.h
│   ├── display_api.h / display_config.h / display_globals.c/.h
│   ├── hal/                  hal_system / hal_timer / hal_sci
│   ├── driver/               drv_dwin（迪文指令驱动） / drv_uart（RTC + SCI2 ISR）
│   ├── middleware/           mid_fmt（数值格式化）
│   └── app/                  swc_display（界面刷新 SWC）
└── legacy/                   原程序存档（只读参考，不参与编译）
    ├── 2025VCU_最终验证版.c
    └── yb26BAHA_display.c
```

## 三、两套程序速览

### vcu/ —— 主控（64脚）
- 输入：双路 CAN 角位移油门、AD6 油压、AD5 霍尔电流、AD13 小电池电压、九轴 SCI、BMS CAN 0x1E1/0x1E2、60 脚倒档输入、59 脚安全回路
- 输出：33/34 脚 TPM1 低有效 PWM（前/后电机）、46 脚 BRK_sgn 光耦低刹、45/36/48 脚倒档三灯、44 脚蜂鸣器、35 脚待驶灯、SCI2 → 仪表 0x03 帧（16 字节）
- 安全逻辑：制动优先（油门≥0x37 且制动≥阈值 500ms → 锁止到油门<50%）、完全制动锁存、油压传感器故障确认、油门 CAN 超时/越界/不一致故障升级与恢复确认

### display/ —— 仪表（32脚）
- 收主控 SCI2 的 0x03 帧 → 解析行程/小电池/总电流/电池温度/故障字
- 迪文 T5UIC2 指令（0x55 文字 / 0x70 图片 / 0x5F 背光 / 0x71 区域恢复）刷新 5 行数值
- 中文标签分步重画 + 数值变化才刷新（防花屏/防闪烁）

## 四、如何用 CodeWarrior 编译

拆解只改文件组织，不改工具链。在 CodeWarrior HCS08 里：

1. 新建/打开工程（目标 MCU：MC9S08DZ60，与里程碑原工程设置一致）；
2. `Add Files…` 把对应程序目录下**全部 .c**（含 hal/driver/middleware/app 子目录）和 `main.c` 加入源码组；
3. Include 路径：把程序根目录（`vcu/` 或 `display/`）加入 User Paths——`vcu_api.h`/`display_api.h` 内的相对 include 基于它；
4. 编译、链接生成 S19 烧录。

> ⚠️ 两个程序是两颗不同的 DZ60（64 脚主控 / 32 脚小芯片），**分别建两个工程**，不要混编。

## 五、Phase-2 待办（重构路线）

- [ ] CodeWarrior 建工程并验证编译（本拆解的第一个待办）
- [ ] ISR 里的协议解析下沉中间件 `mid_proto`（Canrx 的 BMS/油门帧解析、Sci1rx 的 0x53 帧解析、display 的 Sci2rx 帧解析）
- [ ] SWC 内的寄存器直写清零（倒档/启动灯/蜂鸣器 → 改调 HAL 引脚接口）
- [ ] 调度表化：`App_Schedule_Run` 的固定序列 → `tasks[]` 周期表（加功能只改表）
- [ ] Simulink 建模 + Embedded Coder 生成 SWC（`app/ctrl_gen/`，永不手改）
- [ ] 切换目标芯片 SK322X407：只重写 `hal/`（+ 部分 driver 寄存器实现）
- [ ] SIL：`hal_mock.c` 替身 + pytest 闭环用例（制动优先、限功率、帧回归）

## 六、说明

- 本仓库代码来自已实车验证的生产程序，Phase-1 拆解**不改变任何控制逻辑与参数**；
  所有标定值、阈值、调试开关原样保留在 `vcu_config.h` / `display_config.h`。
- 历史版本与资料：`D:\Links\Desktop\26ybbaja\`（本机工作资料，不入库）。
