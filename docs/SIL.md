# SIL（软件在环）说明

> 状态：**规划中，尚未实现**。当前仓库没有 `sil/` 下的可运行代码，`sil/README.md` 只是占位说明。本文说明它是什么、为什么需要、准备怎么做，以及依赖哪些前置重构。

## 1. SIL 是什么、不是什么

SIL（Software-in-the-Loop，软件在环）：把**固件的应用层/服务层 C 代码原样编译到 PC 上运行**，用模拟的 HAL/驱动喂入传感器值、CAN/UART 帧和时间节拍，检查输出（油门百分比、PWM 命令、制动锁存、状态机、指示灯、仪表帧）是否符合业务规则。

| 阶段 | 在哪里跑 | 被测对象 | 我们有没有 |
|---|---|---|---|
| MIL 模型在环 | PC，Simulink | 控制模型本身 | 没有（还没建模） |
| **SIL 软件在环** | PC，本机编译器 | 真实 C 代码 + mock 硬件 | **规划中，本文对象** |
| PIL 处理器在环 | 目标芯片/仿真器 | 生成代码在目标上跑 | 没有 |
| FIL/HIL 硬件/固件在环 | 台架或实时仿真器 | 整个控制器固件 + 真实 I/O | 只有实车/台架手动测试；Purdue 用 `tests/fil`（预编译 ELF + 场景 JSON） |

**SIL 不是四层之一**：它不是固件运行时组件，不参与 S19 链接，不占 MCU 的 Flash/RAM/时间。它是测试基础设施，所以单独放 `sil/`，不放进 `vcu/`。

行业里同类做法的位置：公司 sbw 仓库的 `components/sil_platform`、`components/siltests`、`components/sil_mocks`（RTE mock 由 ARXML 生成）+ Bazel 的 `:sil-all`；Purdue 的 `tests/`（GoogleTest 单测）+ `tests/fil`（板级仿真）。E-BAJA 规模不同，只取“PC 上跑真实应用代码 + 注入场景 + 断言”这一核心。

## 2. 为什么 E-BAJA 需要 SIL

1. **安全相关规则多且带时序**：制动优先 500 ms 触发、解锁需 300 ms 确认且油门严格 <50%、油门故障 4 个周期升级 0x7F / 正常 2 个周期才恢复、制动档位多组迟滞阈值、启动状态机 0x2A 待驶 1 s 灯 / 2.5 s 蜂鸣器。实车或台架复现这些边界（临界抖动、刚好 3 个周期故障、多积压一个节拍）成本高、危险且不可重复。
2. **“行为等价”目前只靠人工比对**：Phase-1/1.5 拆解改了大量文件位置和函数名，没有自动化回归。SIL 能把这些规则变成可重复执行的用例，以后每次重构、改标定、换驱动实现都能一键回归。
3. **为生成器兜底**：将来 Simulink 生成 `torque_vector`（可能还有 `vehicle_fsm`）时，手写版作为参考模型，在 SIL 里做“手写 vs 生成”的 back-to-back 对比；生成代码出问题时能定位是模型还是集成。
4. **故障注入**：SIL 可以轻松制造传感器断线（`br_jg` 注入 108 以下/961 以上）、CAN 帧丢失、错误油门原始值、安全回路断开等场景，验证失效安全路径。这些在实车上要么难做要么有风险。

## 3. 当前阻碍（为什么现在还不能跑）

| 阻碍 | 位置 | 解决 |
|---|---|---|
| 应用层直写端口寄存器、直读引脚 | `vehicle_fsm.c`、`sdc_monitor.c`、`driveline.c`、`drv_rtc.c` 等直接出现 `PTDD/PTAD/PTBD/PTBDD/PTCD` | Phase-2 输出驱动化：应用层改调 `DrvLed/DrvBuzzer/DrvGpio`，寄存器只在 HAL/驱动 |
| 应用层直接依赖 CodeWarrior 关键字/头 | 各文件 `#include <hidef.h>`、`"derivative.h"`，`DisableInterrupts/EnableInterrupts`、`__RESET_WATCHDOG`；`byte/word/ulong` 等类型来自编译器头 | PC 侧提供 shim 头（见 §4）；关键节进 HAL 或 shim 成空宏 |
| 中断函数含协议解析 | `drv_can.c Canrx()`、`drv_uart_imu.c Sci1rx()`，`interrupt` 是 HCS08 CodeWarrior 语法 | Phase-2 ISR 只收字节、解析下沉 `common_libs/can_library`；SIL 不编译真实 ISR，直接调解析函数或注入共享变量 |
| 节拍来自真实 RTC 中断 | `drv_rtc.c` | 测试里用显式 `tick_10ms()` 推进时间，而不是等真实定时器 |
| 驱动与 HAL 强绑定 | `drv_pwm.c` 末尾写 TPM 比较寄存器等 | SIL 链接 mock 的 `hal_*`/`driver` 实现，不编译真实寄存器代码 |

## 4. 目标形态（规划，未实现）

```
sil/
├── README.md            占位说明（已有）
├── shims/               PC 侧替代 <hidef.h> / "derivative.h"：byte/word/ulong/ulong typedef、
│                        DisableInterrupts/EnableInterrupts/__RESET_WATCHDOG 空宏
├── mocks/               替代 driver/hal 的可控实现：
│                        mock_adc：按通道注入 ADC 原始值序列
│                        mock_pwm：记录每次 pwm1_set_split_percent(front,rear) 调用
│                        mock_gpio：记录 46 脚光耦、LED、蜂鸣器等输出电平
│                        mock_sci：抓取 Telem 发出的 16 字节帧
│                        mock_tick：tick_10ms() 驱动 ds_bz/fs_bz/年龄计数，等价 drv_rtc 计时
│                        帧注入：feed_bms_1e1()、feed_throttle_encoder()、feed_imu_0x53() 等
└── tests/               场景与断言（pytest 调用主循环模型，或 C 测试程序）
```

编译边界（目标）：PC 编译 `vcu/components/**`、`vcu/common_libs/**`、`vcu/scheduler/scheduler.c`（可能还有纯算法的 driver），链接 `sil/mocks/` 与 shims；不编译 `hal/*.c`、真实 ISR 与寄存器代码。
测试驱动方式：一个“虚拟 ECU”对象持有全部全局变量与 mock 输出；测试脚本按 10 ms 步长调 `tick_10ms()` 与 `App_Run()`（或按业务需要只推进 20 ms 节拍），随后读取 `X`、`ym_bz`、`brake_lock`、`start_bz`、`front_cmd`、`rear_cmd`、mock 记录的 PWM/引脚/帧并断言。

> 实现语言建议：mock 与胶水用 C（与固件同编译器行为，整数运算完全一致），场景组织与断言可用 Python + `ctypes` 或 pytest 调编译出的共享库；也可参考 Purdue 用 GoogleTest。首个迭代不要追求框架，先跑通一个场景。

## 5. 首批用例清单（与 `docs/业务逻辑.md` 规则编号对应）

| 用例组 | 覆盖规则 | 示例断言 |
|---|---|---|
| 油门量程/一致性/死区 | PB-02~PB-07 | 原始值 0~4 → X=0；右 40 左 51 → 原因码 3、X=0；原始值 70（max+5）有效并钳到 65；>70 → 原因码 2 |
| 油门超时与恢复/升级 | PB-04、PB-08、PB-09 | 连续 10 个 tick 无帧 → 无效；1 个有效周期仍 `ym_bz=0x01`、X=0；第 2 个有效周期 `ym_bz=0`、ready=1；异常满 4 个周期 → `ym_bz=0x7F` |
| 制动档位迟滞 | BR-04~BR-09 | 189 不升档、190 进 LIGHT；181 退 LIGHT、182 保持；285/310 在 PARTIAL/LIGHT 间；365/413 在 FULL/PARTIAL 间；故障注入 107/962 连续 3 周期 → `brake_sensor_fault=1`、stage=FULL、percent=100 |
| 制动优先触发/解锁 | BP-01~BP-09 | `ym_xz>=0x37` 且 `br_jg>=212` 连续 24 个 20 ms 请求未锁、第 25 个锁；锁后松制动仍锁；`X>=50` 时永不解锁；`X<50` 且 `br_jg<=365` 连续 15 个请求 → 解锁；解锁后 `X>=50` 且 `br_jg>=212` 立即重锁；`brake_lock` 使 `drive_output_allowed()==0` |
| 降额 | DR-01~DR-03 | NONE 不降；brake_percent=50 且请求 50 → 0；brake_percent=30 请求 80 → 56；50% 边界 |
| 缓升 | RP-01~RP-03 | 目标 100 从 0 起：每 20 ms 加 2，差值 ≤2 时直接到目标；目标突降立即跟随 |
| 扭矩分配 | TV-01~TV-08 | 当前 `IMU_SPLIT_ENABLE=0`：任何输入 front==rear==clamp(base)；另用 `IMU_SPLIT_ENABLE=1` 的配置编译一组：俯仰 ±20 死区、±150 满偏 20、侧倾 100/250 降额 0~40、超时/无有效帧降级同值、`imu_sensor_fault` 降级同值 |
| 启动状态机与安全回路 | VF-01~VF-15、SD-01~SD-02 | `throttle_data_ready=0` 不启动；`X>5` 取消；进 0x2A 后灯亮脉冲=100、蜂鸣器=250；1 s 灯灭、松按钮进 0x3A 灯常亮；0x2A 松制动取消；`ym_bz=0x7F` 在 0x3A → 退状态并清 PWM；`ym_bz=0x01` 在 0x3A → 状态保持但 `drive_output_allowed()==0`；安全回路断开 → 立刻全关断、任何模式 `drive_output_allowed()==0` |
| 输出允许真值表 | DE-01~DE-08 | 枚举 `ym_bz`、`brake_sensor_fault`、`brake_lock`、`brake_stage`、`start_bz`、`scs_bz` 组合 |
| 仪表帧与故障码 | TL-01、§5.2、§5.3 | 给定输入字段断言 16 字节逐字节相等及 XOR；故障码优先级（BMS 超时压过其他、报警码透传、0xF101/0xF104/0xF102/0x00FF 顺序） |
| 遥测周期 | TL-01 | 无 `fs_bz` 不发；有请求发 16 字节且只消费一个请求 |

## 6. 落地顺序

1. 完成 Phase-2 第 2、3 项（输出驱动化、ISR 瘦身）。
2. 写 shims + 最小 mocks（mock_adc、mock_pwm、mock_gpio），先跑通第一条场景：**制动优先 25 个节拍锁止、15 个节拍解锁**（纯逻辑、不依赖 CAN 解析）。
3. 补油门解析/注入与启动状态机场景；把仪表帧字节回归纳入。
4. 有余力再接覆盖率（gcov/lcov）与生成代码 back-to-back。任何阶段都不要让 SIL 反向侵入固件接口：mock 应实现与真实层相同的头文件函数签名。

## 7. 与生成器的关系

SIL 与代码生成器相互独立但互补：生成器产出的 C（如 `TorqueVector_Step` 的 Simulink 版本）可以直接接入同一套 SIL mocks，与手写版本喂相同输入做双跑对比；SIL 不要求代码必须是生成的，手写业务逻辑同样被它验证。详见 `docs/代码生成器.md`。
