# can_library（占位）

CAN 收发与 ISR 目前在 `driver/drv_can.c`（MSCAN 中断里直接解析 BMS 0x1E1/0x1E2 与两路油门编码器帧）；
`driver/drv_uart_imu.c` 类似。Phase-2：把协议解析下沉为一个「协议/信号库」迁到本目录
（对标 Purdue `can_library` + 其 CANpiler 生成的 codec），ISR 只负责收帧入队。
