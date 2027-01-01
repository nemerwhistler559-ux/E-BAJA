# fault_monitor（占位）

故障状态当前由各子模块自行维护并写入共享全局信号：

- 油门故障：`pedalbox`（`ym_bz` / `ym_js` / `ym_gz1~3`）
- 制动传感器故障：`brake_pressure`（`brake_sensor_fault`）
- ADC 故障：`sensing`（`adc_sample_fault`）

Phase-2：集中故障摘要/仲裁（对标 Purdue `fault_library`）迁入本目录。
