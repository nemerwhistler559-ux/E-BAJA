# E-BAJA — 巴哈赛车电气程序（VCU 主控 + 迪文仪表）

大连理工大学凌魂巴哈车队 · 电气组软件仓库。

本仓库是「按分层嵌入式架构重构后的现有程序」：把原先两个单文件巨石程序（`2025VCU_最终验证版.c` 2008 行 / `yb26BAHA.c` 994 行）拆解为分层模块化工程。

> **当前状态：Phase-1.5**
> - `vcu/` 主控已重组为「四 SWC（`components/`）+ 调度（`scheduler/`）+ 服务库（`common_libs/`）+ 驱动（`driver/`）+ HAL（`hal/`）」，行为与原 2025VCU 最终验证版等价；VCU-3 补上了初次重组漏迁的 `imu_safety` 子模块。
> - `display/` 仪表程序仍为 Phase-1 的四层结构（`app/middleware/driver/hal`），未参与 Phase-1.5 重组。
> - 逻辑与参数未改动；**尚未在 CodeWarrior 中重新编译验证**，第一次编译若报错请以编译日志为准修正细节。
> - Phase-2 重构清单见文末。

---

## 一、架构：全栈四层 + 调度壳

```
应用层(SWC)  →  服务/中间件层(common_libs)  →  驱动层(driver)  →  HAL(hal)  →  MC9S08DZ60
                                ↑ 应用层也直接调用驱动层的设备 API
```

| 层 | 职责 | VCU 目录 | 仪表目录（Phase-1，未重组） |
|---|---|---|---|
| ① 应用层 SWC | 业务规则、状态机、仲裁决策 | `vcu/components/<SWC>/{SourceCode,subModules}/` | `display/app/` |
| ② 服务/中间件层 | 与硬件、整车业务无关的通用处理：滤波、工程量换算、查表、协议编解码 | `vcu/common_libs/` | `display/middleware/` |
| ③ 驱动层 | 设备驱动 + **中断入口**（ISR 只报信，业务在被调度的函数里做） | `vcu/driver/` | `display/driver/` |
| ④ HAL 硬件抽象层 | 寄存器初始化配置 + 原始读写（换芯片只改这层） | `vcu/hal/` | `display/hal/` |

**三条铁律**
1. 生成代码/自动生成物独立成文件、永不手改（后续 Simulink 生成物放对应子模块目录，不改手写包装接口）；
2. 应用层与服务层不出现寄存器名；应用层不直接写引脚，只调用驱动/HAL 接口（现存越层写法的清理清单见 `docs/架构说明.md` §5）；
3. ISR 写在驱动层、体内只报信或收数据；业务由调度调用的 runnable 完成。

**调度现状**：RTC 10ms 节拍中断（`driver/drv_rtc.c`）→ 置 `ds_bz`(20ms 请求，最多积压 3)/`fs_bz`(100ms 请求，最多积压 2) → `scheduler/scheduler.c` 的 `App_Run()` 每轮按固定顺序调用：

```
SigPro_Run → SafetyMonitor_Run → CalMotTrq_Run → Telem_Run
```

各 SWC 自行按 `ds_bz`/`fs_bz` 门控并消费请求。跨 SWC 共享信号走 `vcu_globals.h` 全局变量（替代 AUTOSAR RTE 端口的简化）。Phase-2 计划把固定顺序改为表驱动调度。

**不属于四层、单列的两部分**：`sil/`（PC 上运行的软件在环测试台，规划中）与 `generators/`（构建期代码生成器，规划中）。它们不是固件运行层，详见 `docs/SIL.md`、`docs/代码生成器.md`。

### 文档索引

| 文档 | 内容 |
|---|---|
| [`docs/架构说明.md`](docs/架构说明.md) | 四层逐层清单、依赖规则、两个信号例子、越层残留与 Phase-2、与网页/AUTOSAR 口径对照、SIL 与生成器单列说明 |
| [`docs/业务逻辑.md`](docs/业务逻辑.md) | 全部整车业务规则显式化并编号（`SIG/BR/PB/RV/CM/BP/DR/RP/TV/IM/SD/VF/DE/TL`），含状态机、阈值表、优先级、信号字典；可直接当 SIL 用例依据 |
| [`docs/SIL.md`](docs/SIL.md) | 软件在环是什么/不是什么、现状阻碍、目标目录与 mock、首批用例清单、落地顺序 |
| [`docs/代码生成器.md`](docs/代码生成器.md) | 模型生成（Simulink→`torque_vector`）与协议/配置生成（canpiler 类）两类生成器对 E-BAJA 的作用、成本、节奏与生成物规则 |
| [`docs/拆解对照表.md`](docs/拆解对照表.md) | 原 2008 行函数 → 当前文件的逐项对照、重命名表、已知差异、Phase-2 清单 |

飞书知识库「02_软件工程 / 软件架构详解、软件开发流程」为导读材料，可能与仓库最新结构存在滞后；以本仓库 `docs/` 与代码为准。

---

## 二、目录结构

```
E-BAJA/
├── README.md                 本文件
├── docs/
│   ├── 架构说明.md            全栈四层 + 调度；SIL/生成器单列
│   ├── 业务逻辑.md            编号化的整车业务规则
│   ├── SIL.md                软件在环说明（规划）
│   ├── 代码生成器.md          生成器说明（规划）
│   └── 拆解对照表.md          原函数 → 新文件对照 + 已知差异 + Phase-2
├── vcu/                      主控程序（64脚 MC9S08DZ60）
│   ├── main.c                入口：HAL 初始化序列 + for(;;) App_Run()
│   ├── vcu_api.h             汇总头（按层 include 全部模块）
│   ├── vcu_config.h          全部阈值/标定常数/功能开关/调试开关
│   ├── vcu_globals.c/.h      全局变量 + 标定表（段属性保持原样）
│   ├── scheduler/            调度：App_Init / App_Run（替代原 app_schedule）
│   ├── components/           ① 应用层：4 个 SWC，各带 subModules 子模块
│   │   ├── SigPro_VCU_SWC/         sensing / brake_pressure / pedalbox / driveline
│   │   ├── CalMotTrq_VCU_SWC/      brake_priority / derate / ramp / torque_vector
│   │   ├── SafetyMonitor_VCU_SWC/  imu_safety / vehicle_fsm / sdc_monitor / drive_enable / fault_monitor(占位)
│   │   └── Telem_VCU_SWC/          fault_code / dash_frame
│   ├── common_libs/          ② 服务/中间件层：filter / dearunits / lerp_lut / utils / can_library(占位)
│   ├── driver/               ③ 驱动层：drv_adc / drv_pwm / drv_rtc / drv_can / drv_uart_imu
│   └── hal/                  ④ HAL：hal_system / hal_timer / hal_adc / hal_sci / hal_pwm / hal_can / hal_gpio
├── display/                  仪表程序（32脚 MC9S08DZ60 → 迪文 T5UIC2 串口屏，仍为 Phase-1 四层结构）
│   ├── main.c
│   ├── app_schedule.c/.h
│   ├── display_api.h / display_config.h / display_globals.c/.h
│   ├── hal/                  hal_system / hal_timer / hal_sci
│   ├── driver/               drv_dwin（迪文指令驱动） / drv_uart（RTC + SCI2 ISR）
│   ├── middleware/           mid_fmt（数值格式化）
│   └── app/                  swc_display（界面刷新 SWC）
├── sil/                      软件在环测试台（仅 README，规划中，不属于四层）
├── generators/               代码生成器脚本与配置（仅 README，规划中，不属于四层）
└── legacy/                   原程序存档（只读参考，不参与编译）
    ├── 2025VCU_最终验证版.c
    └── yb26BAHA_display.c
```

---

## 三、两套程序速览

### vcu/ —— 主控（64脚）
- 输入：双路 CAN 角位移油门、AD6 油压、AD5 霍尔电流、AD13 小电池电压、九轴 SCI1、BMS CAN 0x1E1/0x1E2、60 脚倒档输入、59 脚安全回路
- 输出：33/34 脚 TPM1 低有效 PWM（前/后电机）、46 脚 BRK_sgn 光耦低刹、45/36/48 脚倒档三灯、44 脚蜂鸣器、35 脚待驶灯、SCI2 → 仪表 0x03 帧（16 字节）
- 安全逻辑：制动优先（油门原始值 ≥0x37 且制动 ≥212 连续 500 ms → 锁止，油门严格 <50% 且制动释放确认 300 ms 才解锁）、完全制动立即锁存、油压传感器故障确认（失效按完全制动）、双路油门超时/越界/不一致故障升级与恢复确认、安全回路断开立即撤销启动与输出
- 完整规则与阈值表见 [`docs/业务逻辑.md`](docs/业务逻辑.md)

### display/ —— 仪表（32脚）
- 收主控 SCI2 的 0x03 帧 → 解析行程/小电池/总电流/电池温度/故障字
- 迪文 T5UIC2 指令（0x55 文字 / 0x70 图片 / 0x5F 背光 / 0x71 区域恢复）刷新 5 行数值
- 中文标签分步重画 + 数值变化才刷新（防花屏/防闪烁）

---

## 四、如何用 CodeWarrior 编译

拆解只改文件组织，不改工具链。在 CodeWarrior HCS08 里：

1. 新建/打开工程（目标 MCU：MC9S08DZ60，与里程碑原工程设置一致）；
2. `Add Files…` 把对应程序目录下**全部 .c** 加入源码组：
   - `vcu/`：`main.c`、`scheduler/scheduler.c`、`components/` 下每个 SWC 的 `SWC_*.c` 与全部 `subModules/*/*.c`、`common_libs/*/*.c`、`driver/*.c`、`hal/*.c`（新增了 `components/SafetyMonitor_VCU_SWC/subModules/imu_safety/imu_safety.c`，别漏）；
   - `display/`：`main.c`、`app_schedule.c`、`app/*.c`、`middleware/*.c`、`driver/*.c`、`hal/*.c`；
3. Include 路径：把程序根目录（`vcu/` 或 `display/`）加入 User Paths——`vcu_api.h`/`display_api.h` 内的相对 include 基于它；
4. 编译、链接生成 S19 烧录。

> 两个程序是两颗不同的 DZ60（64 脚主控 / 32 脚小芯片），**分别建两个工程**，不要混编。

---

## 五、Phase-2 待办（重构路线）

- [ ] CodeWarrior 建工程并验证编译（本拆解的第一个待办）
- [ ] 输出设备驱动化：新增 `drv_led`/`drv_buzzer`/`drv_gpio`（或同类命名），`hal_gpio` 补通用读/写；`vehicle_fsm`/`sdc_monitor`/`driveline` 不再直写 `PTxx`；`brake_priority` 经驱动输出 46 脚；Telem 发送包 `drv_uart_dash`；`drv_rtc` ISR 不直接写端口
- [ ] ISR 瘦身：`drv_can`/`drv_uart_imu` 只收字节入缓冲，协议解析下沉 `common_libs/can_library` 与 IMU 协议库
- [ ] 协议布局服务化：`dash_frame` 字节排布下沉通信库（VCU 与仪表两端同源），`fault_code` 码表可随诊断库统一
- [ ] SIL：`sil/shims` + mocks + 首批用例（制动优先、油门合理性、启动状态机、帧回归），见 `docs/SIL.md`
- [ ] Simulink 建模 + Embedded Coder 生成 `torque_vector`（生成物放 `components/CalMotTrq_VCU_SWC/subModules/torque_vector/`，永不手改）；`vehicle_fsm` 视情况评估
- [ ] 协议/配置生成器：CAN 解析下沉时引入最小生成脚本（BMS/油门 codec、0x03 帧），见 `docs/代码生成器.md`
- [ ] 切换目标芯片 SK322X407：只重写 `hal/`（+ 部分 driver 寄存器实现），上层接口不动

---

## 六、说明

- 本仓库代码来自已实车验证的生产程序；Phase-1/1.5 拆解**不改变任何控制逻辑、阈值与调试开关默认值**；所有标定值、阈值原样保留在 `vcu_config.h` / `display_config.h`。
- `docs/业务逻辑.md` 由当前代码与注释整理，是评审与测试的契约文档；如发现文档与代码/实车规则不符，请提 issue 并以代码为准修订文档。
- 历史版本与资料：`D:\Links\Desktop\26ybbaja\`（本机工作资料，不入库）。
