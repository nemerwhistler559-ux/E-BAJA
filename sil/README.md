# sil/ —— 软件在环测试台（规划中，尚未实现）

本目录预留给 SIL：在 PC 上编译 `vcu/components`、`vcu/common_libs`、`vcu/scheduler` 的真实 C 代码，用 mock 的 HAL/驱动注入传感器值、CAN/UART 帧与时间节拍，断言业务输出。

- SIL 是测试基础设施，**不是固件四层的一部分**，不参与 S19 链接，不占 MCU 资源。
- 当前没有任何可运行代码；在 Phase-2 完成输出驱动化与 ISR 瘦身之前无法落地。
- 完整说明（目的、前置条件、目标结构、首批用例、落地顺序）见 [`../docs/SIL.md`](../docs/SIL.md)。
