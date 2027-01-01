# generators/ —— 代码生成器（规划中，尚未引入）

本目录预留给构建期代码生成脚本与配置（Purdue `canpiler` 思路：由 JSON/YAML 协议与配置定义生成 CAN codec、帧布局、枚举表等）；Simulink/Embedded Coder 生成的控制算法 C 文件不放在这里，而是放到对应子模块目录（首批目标 `vcu/components/CalMotTrq_VCU_SWC/subModules/torque_vector/`）。

- 当前没有任何生成脚本或生成代码。
- 生成器是构建期工具，**不是固件四层的一部分**；产物是普通 C 源文件/头文件，由 CodeWarrior 编译。
- 生成器对 E-BAJA 的作用、两类生成器的区别、落地节奏与生成物管理规则见 [`../docs/代码生成器.md`](../docs/代码生成器.md)。
