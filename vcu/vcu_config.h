/* vcu_config.h —— 全部参数宏 / 标定常数开关（原文件 25-190 行原样迁出） */
#ifndef VCU_CONFIG_H
#define VCU_CONFIG_H

/*
 * ======================== 调试开关 1：行程通讯测试 ========================
 *
 * LINE_COMM_TEST 用来判断“行程不变化”到底是 AD5/62脚采集问题，还是 64脚主控 -> 32脚小芯片 -> 屏幕
 * 这条通讯链路的问题。
 *
 *   LINE_COMM_TEST = 1：测试模式。
 *      不使用 AD5/62脚真实采集值，而是在发送给 32脚小芯片前，临时把 line_disp_mm 改成
 *      0~200mm 自动往返变化的假数据。此时屏幕行程应在 0.00cm~20.00cm 之间自动变化。
 *
 *   LINE_COMM_TEST = 0：正常模式。
 *      发送 AD5/62脚真实采集换算出来的测试行程。正式使用必须保持为 0。
 *
 * 注意：这个开关只影响发给屏幕的“行程”数据，不改变 AD5/62脚采集本身。
 */
#define LINE_COMM_TEST 0

/*
 * ==================== 调试开关 2：九轴前后驱动力分配 ====================
 *
 * 九轴传感器角度帧格式：
 *      55 53 RollL RollH PitchL PitchH YawL YawH
 *
 * 数据说明：
 *      Roll  ：侧倾角/横滚角，车身左右倾斜。
 *      Pitch ：俯仰角，车头抬起/压下，上坡下坡主要看这个。
 *      Yaw   ：航向角，目前暂时不用。
 *
 * 文档换算公式：
 *      角度 = 原始 signed short / 32768 * 180°
 *
 * 本程序内部为了避免使用浮点数，把角度放大 10 倍保存：
 *      25 表示 2.5°，150 表示 15.0°。
 *
 * 重要说明：
 *      你现在的 0~5V 油门如果是“转速给定”，不是“电流/转矩给定”，
 *      就不应该直接按俯仰角分配前后油门，否则本质是在分配前后目标转速。
 *      所以当前默认 IMU_SPLIT_ENABLE = 0，只保留代码，不启用前后分配。
 *      以后如果控制器改成电流/转矩控制，或者确认 0~5V 是电流/转矩给定，再改成 1。
 */
#define IMU_SPLIT_ENABLE          0     /* 0=关闭九轴分配，前后两路同油门；1=启用九轴分配 */
#define PITCH_DEADBAND_D10        20    /* 俯仰角死区：2.0°以内认为是噪声/小坡，不调整前后分配 */
#define PITCH_FULL_D10            150   /* 俯仰角达到15.0°时，前后偏置达到最大值 */
#define PITCH_MAX_BIAS_PERCENT    20    /* 最大前后油门偏置：20个百分点，例如50%可变成前30%/后70% */
#define ROLL_DERATE_START_D10     100   /* 侧倾角超过10.0°开始总油门降额，防止侧倾太大还继续猛加速 */
#define ROLL_DERATE_FULL_D10      250   /* 侧倾角达到25.0°时达到最大降额 */
#define ROLL_MIN_OUTPUT_PERCENT   60    /* 侧倾很大时，总油门最低保留原来的60%，不是直接切断 */
#define PITCH_POSITIVE_REAR_MORE  1     /* 1=Pitch为正时后轮多给；如果实车方向反了，把这里改成0 */

/* 九轴角度帧300ms内必须到达一次；超过此时间只保持前后相同输出，不使用旧姿态。 */
#define IMU_TIMEOUT_TICKS         30

/* 主控到仪表小芯片的显示帧周期：10 个 RTC 节拍 = 100ms。 */
#define DISPLAY_PERIOD_TICKS      10
#define BMS_TIMEOUT_TICKS         50   /* RTC约10ms一次，50次约500ms；超时后仪表显示BMS通信中断。 */

/* 油门缓升步长：每次 20ms 控制周期增加的最大百分比。 */
/* 取值参考：1=约2秒到满油门，2=约1秒，3=约0.67秒。 */
#define THROTTLE_RAMP_UP_STEP_PERCENT  2
#define THROTTLE_RECOVERY_CONFIRM_TICKS 2 /* 油门故障恢复需连续2个20ms周期有效 */
#define THROTTLE_CAN_TIMEOUT_TICKS      10 /* RTC约10ms一次，任一路油门CAN超过约100ms未更新即切断动力 */

/* CAN油门有效量程上限为0x41；任一路大于0x41立即判为油门故障。 */
#define THROTTLE_CAN_MAX_VALUE          0x41
#define PWM_OUTPUT_MAX_PERCENT          91     /* 实测标定：80%=约3.2V，100%=约4.6V，目标4.0V */

/* ============================ 油压制动参数 ============================ */
/*
 * 油压传感器为4~20mA，采样电阻已改为120欧：理论电压约0.48~2.40V。
 * 实车标定：64脚实测0.47V时br_jg约为149，以下阈值按该实测比例换算。
 * 实车运行时有效满制动电压改按1.30V标定；达到或超过1.30V一律按100%完全制动处理。
 * 传感器及机械极限可能达到约2.80V，1.30V以上均属于完全制动，不判为过压故障。
 * 解除阈值低于进入阈值，用于防止压力在临界值附近反复切换制动状态。
 */
#define BRAKE_STAGE_NONE                 0   /* 无制动 */
#define BRAKE_STAGE_LIGHT                1   /* 轻微制动 */
#define BRAKE_STAGE_PARTIAL              2   /* 部分制动 */
#define BRAKE_STAGE_FULL                 3   /* 完全/急刹制动 */

#define BRAKE_PRESSURE_ZERO_ADC        149   /* 实测0.47V对应149，作为0%制动基准 */
#define BRAKE_PRESSURE_SPAN_ADC        264   /* ADC 149~413对应0.47~1.30V，映射为0~100%制动 */
#define BRAKE_LIGHT_ON_ADC             190   /* 重新标定：约0.60V，轻微制动进入 */
#define BRAKE_LIGHT_OFF_ADC            181   /* 重新标定：约0.57V，轻微制动解除 */
#define BRAKE_PARTIAL_ON_ADC           310   /* 重新标定：约0.98V，部分制动进入 */
#define BRAKE_PARTIAL_OFF_ADC          285   /* 重新标定：约0.90V，部分制动解除 */
#define BRAKE_FULL_ON_ADC              413   /* 重新标定：约1.30V，达到后按完全制动 */
#define BRAKE_FULL_OFF_ADC             365   /* 重新标定：约1.15V，低于该值才开始解除锁存 */
#define BRAKE_OVERLAP_PERCENT           50   /* 制动和油门都达到50%时，软件优先制动 */

/* 制动优先规则：油门原始值达到0x37，同时制动踏板达到约0.67V并持续500ms后锁止动力。 */
#define BRAKE_PRIORITY_THROTTLE_ON_RAW  0x37 /* 仅用于制动与油门同时踩下时的锁存触发阈值 */
#define BRAKE_PRIORITY_THROTTLE_OFF     50   /* 锁止后油门必须严格低于50%才允许恢复 */
#define BRAKE_PRIORITY_TIME_TICKS       25   /* 25个20ms周期=500ms */
#define BRAKE_HALF_ADC                  212   /* 实测比例换算：制动优先阈值约0.67V */
#define START_BRAKE_ON_ADC              190   /* 启动流程阈值约0.60V，静止ADC149上方保留约41计数余量 */
#define BRK_SIGNAL_ON_ADC               START_BRAKE_ON_ADC /* BRK_sgn与启动使用相同进入阈值 */
#define BRK_SIGNAL_OFF_ADC              181   /* 约0.57V释放BRK_sgn，形成迟滞避免临界点抖动 */
#define BRAKE_PRIORITY_BRAKE_ON_ADC     BRAKE_HALF_ADC /* 制动优先功能仍按规则标定约0.67V起算 */

/* 当前制动标定策略：1.30V进入完全制动，低于约1.15V才开始解除完全制动锁存。 */

#define BRAKE_SENSOR_MIN_VALID_ADC     108   /* 实测比例换算：低于约0.34V视为短地或断线异常 */
#define BRAKE_SENSOR_MAX_VALID_ADC     961   /* 实测比例换算：高于约3.03V视为过压；2.20~2.80V按完全制动 */
#define BRAKE_SENSOR_FAULT_CONFIRM_TICKS 3   /* 连续3个20ms周期异常，约60ms后锁止 */

#define BRAKE_UNLOCK_CONFIRM_TICKS      15   /* 20ms*15=约300ms，解除锁存前的稳定确认时间 */
#define CONTROL_PENDING_MAX               3   /* 主循环最多积压3个20ms请求，避免长时间发送时完全丢周期 */
#define ADC_WAIT_TIMEOUT_LOOPS          255   /* ADC单次转换最长等待循环，防止ADC故障时无限喂狗 */
#define DISPLAY_PENDING_MAX               2   /* 仪表发送最多积压2个请求，避免发送完成时丢掉新请求 */

/* 46脚是PTA0；根据外部Q27/Q25/Q26电路，PTA0输出高电平时BRK_sgn才被拉到GND。 */
#define BRAKE_MCU_OUTPUT_ACTIVE_HIGH      1

/* 蜂鸣器连接PTB0/44脚；直接操作PTBD最低位，避免位字段写入不可靠。 */
#define BEEP_PIN_MASK                     0x01

/* 倒档输入/输出电气逻辑：60脚收到处理后的12V高电平，45、36、48脚同步置高，驱动两路倒档灯和倒档报警。 */
#define REVERSE_INPUT_ACTIVE_HIGH         1
#define REVERSE_OUTPUT_ACTIVE_HIGH        1
#define REVERSE_DEBOUNCE_TICKS            5   /* 每次按20ms控制节拍计数，连续稳定约100ms后确认。 */
#define REVERSE_ALARM_PIN_MASK          0x02   /* PTB1/48脚：新板DT-ALARM输出 */
#define OLD_REVERSE_ALARM_PIN_MASK      0x04   /* PTB2/50脚：旧板输出，始终保持关闭 */
#define BRAKE_OUTPUT_IN_BENCH_MODE        1   /* 台架模式也执行油压制动和46脚输出测试。 */

/*
 * 纯GPIO测试模式：
 * 1=只初始化端口并测试45脚、46脚，后面的ADC、CAN、PWM、制动和仪表主程序不再执行；
 * 0=关闭纯GPIO测试，恢复执行完整主程序。
 */
#define GPIO_OUTPUT_TEST_ONLY             0
#define GPIO_TEST_46_LEVEL                0   /* 46脚/PTA0：1=高电平，0=低电平 */
#define GPIO_TEST_45_LEVEL                1   /* 45脚/PTC1：1=高电平，0=低电平 */

/*
 * 电机台架测试模式：
 * 1=上电后自动放行启动和安全回路条件，油门有效后直接控制前后两路PWM；
 *   启动条件仍自动放行，但制动压力和46脚硬件低刹保留，便于同时测试油门与制动电路。
 * 0=恢复整车正式逻辑，必须满足启动流程、安全回路和制动保护条件。
 *
 * 测试模式保留双路油门范围和一致性检查，也保留油门缓升；
 * 当前按测试要求取消CAN丢帧超时，CAN停止更新时会继续使用最后一次数据。
 */
#define MOTOR_BENCH_TEST_MODE              0

/*
 * 独立PWM分档扫描测试：
 * 1=完全绕开CAN油门、启动条件和主循环，33脚/34脚每2秒同步切换一次输出档位；
 *   档位依次为软件油门0%、25%、50%、75%、100%，对应最终目标模拟量约0V、1V、2V、3V、4V。
 * 0=关闭扫描测试，恢复执行正常台架程序。
 * 测试时优先用示波器测DZ60第33、34脚；万用表只能看到PWM平均电压。
 */
#define PWM_OUTPUT_SCAN_TEST_ONLY          0

/* 1=固定输出约半油门，便于先检查PWM和后级模拟电压；0=正常油门逻辑。 */
#define PWM_FIXED_HALF_TEST_ONLY           0


/* Safety monitors used by the production startup path. */
#define START_BRAKE_CONFIRM_TICKS     1   /* 1 x 20ms = 20ms */
#define SAFETY_REQUIRE_BMS_FOR_DRIVE  0   /* 启动和动力输出不再要求BMS通信在线 */
#define SAFETY_REQUIRE_IMU_FOR_DRIVE  0
#define SAFETY_BLOCK_BMS_NON_DRIVE     0   /* 启动和动力输出不再受BMS充电请求状态影响 */
#define START_MAX_THROTTLE_PERCENT     5
#if !MOTOR_BENCH_TEST_MODE && (GPIO_OUTPUT_TEST_ONLY || PWM_OUTPUT_SCAN_TEST_ONLY || PWM_FIXED_HALF_TEST_ONLY)
#error Production mode cannot be built with an output test mode enabled.
#endif

#endif /* VCU_CONFIG_H */
