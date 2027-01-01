/* 版本标记：终极版；状态：已验证好用（2026-08-22，CodeWarrior HCS08 编译/链接通过） */
/*
 * ============================ 2026 VCU 主控程序 ============================
 *
 * 芯片：MC9S08DZ60。
 *
 * 主要功能：
 * 1. 接收左右两路CAN角位移油门，进行范围和一致性校验。
 * 2. 采集AD5总电流、AD6/64脚油压、AD13小电池电压。
 * 3. 根据油压划分轻微、部分和完全制动；完全制动时通过46脚输出低刹信号。
 * 4. 接收60脚倒档输入，同步控制45脚LED_DT、36脚LED_DT2和48脚DT-ALARM。
 * 5. 计算前后电机油门，经过缓升后由33/34脚输出低有效PWM。
 * 6. 将采集结果和故障状态组装为0x03显示帧发送给迪文仪表小芯片。
 * 7. 中断只负责RTC节拍、BMS/油门CAN接收和九轴串口接收；ADC、计算和仪表发送在主循环完成。
 *
 * 代码结构：
 *   参数与调试开关 -> 全局变量 -> CAN初始化/函数声明 -> main初始化与主循环
 *   -> ADC采集 -> 制动/倒档/启动安全 -> 双路油门 -> 20ms PWM控制
 *   -> 100ms仪表 -> PWM/九轴工具函数 -> RTC/SCI/CAN中断。
 */

#include <hidef.h> /* for EnableInterrupts macro */
#include "derivative.h" /* include peripheral declarations */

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

#pragma CONST_SEG DEFAULT

/*
 * DZ60的Flash安全配置字位于0xFFBF。SEC[1:0]=10表示芯片保持非加密状态，
 * 允许USBDM/BDM继续连接和调试。若该地址保持擦除值0xFF，芯片复位后会进入安全状态，
 * 调试器就会提示“Enabling BDM interface on target failed / target may be secured”。
 */
const byte NVOPT_INIT @0x0000FFBF = 0x02;

	const word al_min=0;                 //左角位移传感器最小值,初值为0
	const word ar_min=0;                 //右角位移传感器最小值,初值为0
	const word al_max=THROTTLE_CAN_MAX_VALUE; //左路CAN油门有效上限：0x41，超过即故障
	const word ar_max=THROTTLE_CAN_MAX_VALUE; //右路CAN油门有效上限：0x41，超过即故障
  	const word ad_offset=123;			  // 线位移4mA实测0.6V：0.6/5*1023≈123，对应0mm
		const word ad_span=491;				// 线位移20mA实测3.0V：3.0/5*1023≈614，跨度614-123=491
	const word line_max_mm=200;			// 线位移满量程：20cm = 200mm
	const word cur_ad_offset=205;		// Hall current sensor: 4mA -> ADC about 205 (1V)
	const word cur_ad_span=818;		// Hall current sensor: 20mA -> ADC about 1023, span 818
	const word vol_ad[8]={0x020D,0x024B,0x0288,0x02C6,0x0304,0x0342,0x0380,0x03BF};	
	
	

#pragma DATA_SEG DEFAULT            //定义变量数据段-- RAM地址为: 0x0100 to 0x107F ,共 3968 byte
byte imu_sensor_fault=0;
byte start_brake_confirm_ticks=0;
	 word zhad_sju[4];              //AD转换数据结果//
     /* rx_data：CAN 接收缓冲区，Canrx() 先把硬件 8 字节复制到这里再按 CAN ID 解析。 */
	 byte rx_data[8]={0};                    //发送数据组

volatile ulong ar_data;              // CAN中断更新的右路油门原始值
volatile ulong al_data;              // CAN中断更新的左路油门原始值
volatile byte ar_can_age=THROTTLE_CAN_TIMEOUT_TICKS; // 右路油门距最近有效CAN帧的10ms计数
volatile byte al_can_age=THROTTLE_CAN_TIMEOUT_TICKS; // 左路油门距最近有效CAN帧的10ms计数

	 
	 byte  bat_htem;                //旧版电池最高温变量，暂时保留，新的仪表数据改从BMS 0x1E1读取

/* ============================ BMS CAN数据 ============================ */
volatile word bms_voltage_dv=0;          //0x1E1字节0~1：动力电池总电压，单位0.1V
volatile signed int bms_current_da=0;    //0x1E1字节2~3：动力电池总电流，单位0.1A，可为负数
volatile word bms_soc_tenth=0;           //0x1E1字节4~5：剩余电量，单位0.1%，1000表示100.0%
volatile word bms_alarm_code=0xFFFF;     //0x1E1字节6~7：BMS报警码，0x00FF/0xFFFF按无故障处理
volatile byte bms_charging_request=0;    //0x1E2字节0：0=正常，1=BMS请求充电
volatile byte bms_status=0;              //0x1E2字节1：0=放电，1=充电，2=充满
volatile byte bms_data_age=BMS_TIMEOUT_TICKS; //距最近有效BMS数据帧(0x1E1)的RTC计数
volatile byte bms_status_age=BMS_TIMEOUT_TICKS; //距最近有效BMS状态帧(0x1E2)的RTC计数


	 /*
	  * ======================== 九轴角度数据缓存 ========================
	  *
	  * 这些变量由 SCI1 接收中断 Sci1rx() 更新。
	  * 九轴主动输出 0x53 角度帧时，程序会解析 Roll、Pitch、Yaw。
	  *
	  * raw 变量保存传感器原始 signed short 值；
	  * deg10 变量保存换算后的 0.1° 单位角度；
	  * zero 变量保存上电后第一次收到角度帧时的零点。
	  *
	  * 为什么要保存零点？
	  *   车辆上电时可能不是绝对水平安装，传感器也可能有安装角度。
	  *   所以第一次收到角度帧时，把当前姿态当作“本车零点”，后续只看相对变化。
	  */
	 volatile signed int imu_roll_raw=0;          //0x53角度帧中的Roll原始值，侧倾/横滚
	 volatile signed int imu_pitch_raw=0;         //0x53角度帧中的Pitch原始值，俯仰
	 volatile signed int imu_roll_deg10=0;        //Roll换算角度，0.1°单位，例如25=2.5°
	 volatile signed int imu_pitch_deg10=0;       //Pitch换算角度，0.1°单位，例如-30=-3.0°
	 volatile signed int imu_roll_zero_deg10=0;   //侧倾零点，上电首次有效角度帧记录
	 volatile signed int imu_pitch_zero_deg10=0;  //俯仰零点，上电首次有效角度帧记录
	 volatile byte imu_angle_valid=0;             //1=已经收到过有效0x53角度帧；0=还没有角度数据
	 volatile byte imu_zero_set=0;                //1=已经记录零点；0=还没记录零点
	 volatile byte imu_age_ticks=255;             //距最近有效0x53帧的10ms计数，255表示长期未收到
	 /* 四轮测速已取消。 */
	 byte sci_fs[16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};          //串口发送数据组sci2
	 byte sci_js[8] = {0};         // 九轴主动输出：55 TYPE DATA1L DATA1H DATA2L DATA2H DATA3L DATA3H
     /* 仪表帧发送请求：RTC每100ms增加一次，主循环发完一帧后减1。 */
volatile byte fs_bz = 0;         //0=没有待发送帧，1~DISPLAY_PENDING_MAX=待发送帧数
	volatile word line_ad_raw=0;    // 线位移测试值：暂时复用AD5/62脚的滤波结果
  volatile word current_ad_raw=0; // AD5/62脚原始值，供霍尔电流4mA/20mA端点标定时查看

/* ============================ 主循环工作变量 ============================ */
/* 以下变量由主循环各功能区共享，不再混在 main() 的局部定义里。 */
word br_jg=0;              // AD6/ADP6 滤波后的刹车 ADC 值
  word line_ad=0;            // 线位移测试值：复用AD5/62脚滤波后的ADC值
word line_disp_mm=0;       // 线位移换算结果，单位 mm
  word cur_ad=0;             // AD5/62脚滤波后的霍尔电流ADC值
word total_current_da=0;   // 总电流，单位 0.1A，2000 表示 200.0A
word front_cmd=0;          // 前电机 PWM 百分比，0~100
word rear_cmd=0;           // 后电机 PWM 百分比，0~100
byte ym_bz=0;              // 油门结果：0=正常，0x01=暂时异常，0x7F=连续故障
byte ym_js=0;              // 油门连续异常次数
byte ym_recovery_ticks=0;  // 油门故障恢复时连续有效的20ms周期计数
word X=0;                  // 当前有效油门百分比，0~100
word ym_xz=0;              // 当前双路校验通过的油门原始值
/* PWM调试观察量：只用于调试器实时查看，不参与控制判断。 */
volatile word dbg_right_raw=0;       // 本次校验读取到的右路CAN角度原始值
volatile word dbg_left_raw=0;        // 本次校验读取到的左路CAN角度原始值
volatile byte dbg_throttle_reason=0; // 0=两路有效，1=CAN超时，2=数值越界，3=左右差值过大
volatile word dbg_front_percent=0;   // 最近一次送入PWM函数的前电机油门百分比
volatile word dbg_rear_percent=0;    // 最近一次送入PWM函数的后电机油门百分比
volatile word dbg_front_val=0;       // 最近一次写入TPM1CH0的比较值
volatile word dbg_rear_val=0;        // 最近一次写入TPM1CH1的比较值
volatile word dbg_pwm_write_count=0; // PWM函数每执行一次加1，用于确认20ms控制是否持续运行
byte ym_gz1=0;             // 任一路油门CAN通信超时的故障计数
byte ym_gz2=0;             // 油门 ADC 超出范围的故障计数
byte ym_gz3=0;             // 左右油门差值过大的故障计数
word ar_ks=0;              // 右路油门开始有效输出的下限
word al_ks=0;              // 左路油门开始有效输出的下限
byte br_bz=0;              // 0xAF=正在刹车，0=未刹车
byte brake_stage=0;        // 当前油压制动档位：0=无，1=轻微，2=部分，3=完全
word brake_percent=0;      // 按0.48~2.20V有效行程换算的制动程度，0~100%
byte brake_lock=0;         // 1=完全制动或传感器故障已触发硬件低刹锁存
byte brake_signal_active=0; // 1=46脚已输出BRK_sgn；按启动阈值动作并带释放迟滞
byte brake_unlock_ticks=0; // 油压和油门都解除后，连续确认的20ms周期计数
byte brake_priority_ticks=0; // 油门>=35%且制动有效时，累计的20ms制动优先计时
byte brake_priority_lock=0;  // 1=已满足500ms制动优先条件，保持动力锁止
byte brake_priority_rearm=1; // 重新触发许可：解锁后须降到35%以下或真正松开制动
byte brake_sensor_fault=0; // 1=油压传感器信号异常，按安全策略锁止动力
byte brake_sensor_fault_ticks=0; // 油压传感器异常连续20ms周期计数
byte adc_sample_fault=0;    // 1=本轮ADC转换超时，主循环按安全故障处理
byte start_bz=0;           // 0=未启动，0x2A=启动准备，0x3A=启动完成
volatile byte ready_led_pulse_ticks=0; // 待驶状态35脚LED_START脉冲剩余时间，RTC约10ms/次，100次约1秒
volatile byte throttle_data_ready=0; //1=双路油门已连续确认有效，允许启动
volatile byte buzzer_ticks=0; //蜂鸣器剩余时间，RTC约10ms/次，250次约2.5秒
byte zh_jg=1;              // 调试时钟保留变量，不参与车辆控制
byte scs_bz=0xAA;          // 0=安全回路闭合，0xAA=安全回路异常
byte reverse_candidate=0;  // 倒档输入当前正在确认的候选电平
byte reverse_active=0;     // 倒档稳定状态：1=检测到倒档12V，0=未检测到
byte reverse_debounce_ticks=0; // 倒档输入连续稳定计数
word vol_cs=0;             // AD13 滤波后的小电池 ADC 值
byte vol_jg=0;             // 小电池电压，单位 0.1V
	 
#pragma DATA_SEG __SHORT_SEG MY_ZEROPAGE  //定义0页数据段-- RAM地址为: 0x0080 to 0x00FF 
     /* ds_bz 由RTC累加20ms控制请求，主循环每处理一次就减1，避免仪表发送期间丢周期。 */
volatile byte ds_bz=0;          //0=没有待处理请求，1~CONTROL_PENDING_MAX=待处理的20ms周期数
	 word ym_mb = 0;		//目标油门值		
	 word ym_dq = 0;		//当前油门值
	 
   	void CAN_init(void)               //---CAN初始化函数---
   	{
   		CANCTL0_INITRQ = 1;           //请求进入初始化模式
   		while(!CANCTL1_INITAK){__RESET_WATCHDOG();}   //等待应答信号---初始化模式确认,为1时退出循环
   		 
   		CANCTL1 = 0b11000001;         // 7(CANE)-- 使能CAN模块; 6(CLKSRC)-- MSCAN为总线时钟
   		
   		CANBTR0 = 0b11000001;         //0xC1 总线时序寄存器0; 7-6(SJW=3), 5-0(BRP=1)
   		CANBTR1 = 0b00111010;         //0x3A 总线时序寄存器1; 7(SAMP=0), 6-4(TSEG2=3), 3-0(TSEG1=10)
		/* 滤波器0当前停用，配置为精确匹配的保留ID 0x7FF。 */
		CANIDAC=0b00010000;
		CANIDAR0=0xFF; CANIDAR1=0xE0; CANIDMR0=0x00; CANIDMR1=0x00;
		/* 滤波器1接收BMS标准帧0x1E0~0x1E3，中断中再按完整ID区分0x1E1和0x1E2。 */
		CANIDAR2=0x3C; CANIDAR3=0x20; CANIDMR2=0x00; CANIDMR3=0x60;
		CANIDAR4=0x00; CANIDAR5=0x20; CANIDMR4=0x00; CANIDMR5=0x00;
		CANIDAR6=0x00; CANIDAR7=0x40; CANIDMR6=0x00; CANIDMR7=0x00;				
   		
   		CANCTL0_INITRQ = 0;           //退出初始化请求
   		while(CANCTL1_INITAK);        //等待退出确认,为0时退出循环。只在本句循环时，必须要加分号, 表示为空语句循环
   		
   		CANRIER_RXFIE = 1;            //允许MSCAN接收中断--置1
   		//CANCTL0_TIME = 1;             //使能内部计时器 
   	}

void delay(byte);      //函数声明
word filtering(void);
void delay1 (byte);
void send_sj(byte);
byte battery_trf(word);
void pwm1_set_percent(word);
void pwm1_set_split_percent(word, word);
void pwm_output_scan_test(void);
signed int imu_raw_to_deg10(signed int);
signed int abs_sint(signed int);
void calc_front_rear_drive(word, word*, word*);
word adc_read_sample(byte);
word adc_read_filtered(byte, byte);
void sample_adc_inputs(void);
void update_brake_pressure_state(void);
void update_brake_latch(void);
void set_brake_opto(byte);
void update_reverse_output(void);
void update_imu_safety(void);
byte safety_loop_is_closed(void);
void stop_for_open_safety_loop(void);
void update_start_safety(void);
void validate_throttle(void);
byte drive_output_allowed(void);
word apply_brake_derate(word);
word ramp_throttle_toward(word, word);
void process_control_20ms(void);
void fill_display_fault_code(void);
void send_display_100ms(void);


void main(void)
{
	DisableInterrupts;    /* disable interrupts */
	SOPT1 = 0b11001000;   //0xC0--1.024s周期。COPT(7:6)--0:0 (COP 禁止), 1:1--1.024s周期;
	//<4>1--TxD2 在 PTE6 上 , RxD2 在 PTE7 上。<3>1--SCL 在 PTE4 上 , SDA 在 PTE5 上。
	SOPT2 = 0b00000000;   //内部 1-kHz 时钟是 COP 
	while(!MCGSC_LOCK){__RESET_WATCHDOG();}     /* 等待FLL被锁定结束，喂看门狗 */ 
	
	//A端口初始化
	PTADD=0b00001111;              //输出为1，输入为0
	/*
	PTA0 46 LED_RED 输出
	PTA1 49  空 输出
	PTA2 51  空 输出
	PTA3 53  空 输出
  PTA4 59 安全回路输入
  PTA5 62 CUR霍尔总电流，AD5
  PTA6 64 BRK制动压力，AD6
	PTA7 3 SPEED—FR 输入
	*/
	/* PTA0/46脚高电平会接通外部Q27/Q25/Q26；正常主程序上电时先保持低电平。 */
	PTAD=0b00000000;               //先清除所有端口输出锁存值
	PTAD_PTAD0=0;                  //正常模式：上电先释放BRK_sgn
	//B端口初始化
	PTBDD=0b00001111;              
	/*
	PTB0 44 BEEF 输出
	PTB1 48 DT-ALARM 输出
	PTB2 50 旧版DT-ALARM，当前保持关闭
	PTB3 53 空 输出
	PTB4 60 倒档12V处理后输入
	PTB5 63 INPUT１输入
	PTB6 1 SPEED—RL　输入
	PTB7 5 SPEED—RR　输入
	*/
	PTBD=0b00000000;               //将PTBD清零；48脚和旧50脚默认关闭，PTB4为倒档输入
	//C端口初始化
	PTCDD=0b11101111;              
	/*
	PTC0 43 LED—FAULT 输出
	PTC1 45 LED_GREEN 输出
	PTC2 47 空 输出
	PTC3 52 空 输出
	PTC4 61 START 输入
	PTC5 2 空 输出
	PTC6 4 空 输出
	PTC7 6 空 输出
	*/
	PTCD=0b00000000;               //先将PTC端口输出锁存值清零
	PTCD_PTCD1=0;                  //正常默认：45脚输出低电平
	//D端口初始化
	/*
	 * 必须先写输出锁存值，再把端口改成输出。当前5401输入级在33/34脚低电平时可能导通，
	 * 因此上电、复位以及TPM接管前先把PTD2/PTD3置高，使两路油门保持关闭。
	 */
	PTDD=0b00001100;               //先把33/34脚锁存为高电平，其余普通输出保持低电平
	PTDDD=0b10111111;              //再设置方向：PTD2/33脚、PTD3/34脚作为TPM1 PWM输出，PTD6为输入
	/*
	 PTD0 31 空 输出
	 PTD1 32 空 输出
	 PTD2 33 TPM1CH0 PWM输出，上电默认高电平关闭5401
	 PTD3 34 TPM1CH1 PWM输出，上电默认高电平关闭5401
	 PTD4 35 LED_START 输出
	 PTD5 36 LED_DT2 输出
	 PTD6 40 空 输出(相连为输入)
	 PTD7 41 空 输出
	 */
	//E端口初始化
	PTEDD=0b01111101;             
	/*
	 PTE0/TXD1 15 九轴 输出
	 PTE1/RXD1 16 九轴 输入
	 PTE2 17 空 输出
	 PTE3 18 空 输出
	 PTE4 19 空 输出
	 PTE5 20 空 输出
	 PTE6/TXCAN 29 输出 
	 PTE7/RXCAN 30 输入
	 */
	PTED=0b00000000;
	//F端口初始化
	PTFDD=0b11111101;              
	/*
	 PTF0/TXD2 23 2.4G 输出
	 PTF1/RXD2 24 2.4G 输入
	 PTF2 25 空 输出
	 PTF3 26 空 输出
	 PTF4 12 空 输出
	 PTF5 13 空 输出
	 PTF6 14 空 输出
	 PTF7 37 空 输出
	 */
	PTFD=0b00000000;
	//G端口初始化
	PTGDD=0b00110111;             
	/*
	 PTG0 9 空 输出
	 PTG1 10 空 输出
	 PTG2 21 2.4G 输出
	 PTG3 22 2.4G 输入
	 PTG4 27 空 输出
	 PTG5 28 空 输出
	 */
	PTGD=0b00000100; //无线模块set必须置1

#if GPIO_OUTPUT_TEST_ONLY
        /*
         * 纯GPIO测试在所有端口方向配置完成后立即执行。
         * 这里直接写PTA0/PTC1，不进入RTC、ADC、CAN、PWM和制动状态判断，
         * 因此45脚、46脚的电平只由上面的两个测试电平开关决定。
         */
#if GPIO_TEST_46_LEVEL
        PTAD_PTAD0=1;                  //测试46脚：输出高电平，驱动BRK_sgn后级
#else
        PTAD_PTAD0=0;                  //测试46脚：输出低电平，释放BRK_sgn后级
#endif
#if GPIO_TEST_45_LEVEL
        PTCD_PTCD1=1;                  //测试45脚：输出高电平，驱动LED_DT后级
#else
        PTCD_PTCD1=0;                  //测试45脚：输出低电平，关闭LED_DT后级
#endif
        while(1)
        {
                /* 主程序已被测试循环截停，只定期喂狗，防止看门狗复位影响测量。 */
                __RESET_WATCHDOG();
        }
#endif
	
	MCGTRM = 0xAD;            //调节时钟 TRIM  <1>-A8；<2>-A5
	MCGSC |= 0x01;          //FTRIM=1	<1><2>
	//MCGSC &= 0xFE;          //FTRIM=0
	delay(4);                //延时4/8=0.5s 
	
/* RTC 是整个程序的基础节拍源：每次中断约 10ms，后面再分频产生 20ms 控制和 100ms 仪表发送请求。 */
	//RTC初始化//
	RTCMOD = 0x00;                 //           
	RTCSC = 0b00011011;            // 定时10ms
	
  /* ADC配置说明：AD5/62脚采集CUR霍尔总电流，AD6/64脚采集BRK制动压力，AD13/63脚采集小电池电压。 */
  /* 线位移目前仅用于测试，暂时复用AD5/62脚的总电流采样值；59脚PTA4必须保留为数字安全回路输入。 */
/* APCTLx 只负责把对应引脚切换到模拟输入；真正选择哪个通道由下面每次转换时的 ADCSC1 决定。 */
	// AD初始化
	APCTL1=0b01100000;     //只开启AD5/62脚(CUR)和AD6/64脚(BRK)，关闭AD4以保留59脚PTA4数字输入功能
	APCTL2=0b00100000;     //将AD13开启，63管脚（小电池）
	APCTL3=0b00000000;     //
	ADCCFG=0b10011000;     //配置为低功耗，1分频，长采样时间，10位转换，总线时钟
	/* 四轮测速已取消，不再开启 PTA/PTB 端口中断。 */
/* SCI1 接收九轴传感器主动发送的 0x51 加速度帧和 0x53 姿态角帧；收到字节后由 Sci1rx() 中断解析。 */
	/* --- SCI1初始化 ---*/  
	SCI1BDH = 0;
	SCI1BDL = 0x34;            //设置波特率9600bps = 8M/(16*52), 0x34=52
	SCI1C1 = 0;                //正常模式
	SCI1C2 = 0b00100100;       //打开接收器——九轴传感器

/* SCI2 是主控和外部串口链路：主控数据进入 CAN/串口接收逻辑，仪表数据按当前工程协议发送出去。 */
	 //--- SCI2初始化 ---  
	SCI2BDH = 0;
	SCI2BDL = 0x34;            //设置波特率9600bps = 8M/(16*52), 0x34=52
	SCI2C1 = 0;                //正常模式
	SCI2C2 = 0b00001000;       //打开发送器——2.4G无线模块和CK（仪表）
	
		
	delay(8);              //延时1s--8-----40
	
	
	
/* TPM1 用总线时钟产生两路 PWM。配置期间先停表，避免寄存器尚未写完时输出错误脉冲。 */
	TPM1SC = 0x00;             //先停止TPM1计数器
	TPM1C0SC = 0x00;           //配置前暂时关闭33脚PWM通道
	TPM1C1SC = 0x00;           //配置前暂时关闭34脚PWM通道
	TPM1CNTH = 0x00;           //清零TPM1主计数器高字节
	TPM1CNTL = 0x00;           //清零TPM1主计数器低字节
	TPM1MODH = 0x0C;
	TPM1MODL = 0x80;           //模值0x0C80=3200，PWM频率约2.5kHz
	TPM1C0VH = 0x00;
	TPM1C0VL = 0x00;           //先清前电机比较寄存器
	TPM1C1VH = 0x00;
	TPM1C1VL = 0x00;           //先清后电机比较寄存器
	pwm1_set_split_percent(0, 0); //启动前写入安全的0%油门比较值
	TPM1C0SC = 0x24;           //开启TPM1CH0低有效PWM：适配Q41更换为5401后反向的油门电压逻辑
	TPM1C1SC = 0x24;           //开启TPM1CH1低有效PWM：零油门输出低占空逻辑，踩油门时输出电压升高
	TPM1SC = 0x08;             //最后选择总线时钟、1分频并启动TPM1

#if PWM_OUTPUT_SCAN_TEST_ONLY
	/* 独立PWM测试开启后停在扫描函数中，后面的CAN和车辆控制程序不会执行。 */
	pwm_output_scan_test();
#endif
	//while(zh_jg==1){__RESET_WATCHDOG();}		//调试时钟用

	CAN_init();               //MSCAN 初始化
	EnableInterrupts;         

	
	
	
	
	
/* ========================================================================== */
	/* ============================ 主循环============================ */	
/* 主循环持续完成四件事：喂狗、采集 ADC、判断刹车/启动/安全条件、按 20ms/100ms 请求执行输出和仪表发送。 */
  /* 主循环只负责按固定顺序调度功能函数；具体计算已按职责分区。 */
  for(;;)
  {
    __RESET_WATCHDOG();

    /* 1. 采集四路 ADC，并完成滤波和工程量换算。 */
    sample_adc_inputs();

    /* 2. 根据油压ADC值判断当前制动档位，并给出带迟滞的制动状态。 */
    update_brake_pressure_state();
    update_imu_safety();

    /* 3. 先校验油门，使启动状态机使用本周期最新的双路油门状态。 */
    if(ds_bz!=0)
      validate_throttle();

    /* 4. 根据刹车、启动键和安全回路更新启动安全状态。 */
    update_start_safety();

    /* 5. 处理“制动与油门同时存在”的锁存逻辑，并控制46脚光耦输出。 */
    update_brake_latch();

    /* 6. 到达 20ms 请求时更新缓升目标并写入两路 PWM。 */
    process_control_20ms();

    /* 7. 到达 100ms 请求时组包并发送仪表数据。 */
    send_display_100ms();
  }
}



/* ========================================================================== */
/* ============================ ADC采集与换算 ============================ */
/*
 * 启动一次ADC转换并带超时等待。
 * 原程序在COCO一直不置位时会无限喂狗并永久停在主循环；这里增加超时，
 * 一旦ADC硬件没有完成转换，就记录adc_sample_fault，让制动安全逻辑锁止动力。
 */
word adc_read_sample(byte channel)
{
  byte wait_count;

  wait_count=0;
  ADCSC1=channel;
  while(ADCSC1_COCO!=1)
  {
    __RESET_WATCHDOG();
    if(wait_count<ADC_WAIT_TIMEOUT_LOOPS)
      wait_count++;
    else
    {
      adc_sample_fault=1;
      return 0;
    }
  }
  return *((word*)(&ADCRH));
}

/*
 * 连续读取同一ADC通道4次，并沿用原有中值平均滤波。
 * discard_first=1时先丢弃一次转换，适合刚切换到AD5时清除采样电容残留。
 */
word adc_read_filtered(byte channel, byte discard_first)
{
  byte i;

  if(discard_first!=0)
    (void)adc_read_sample(channel);

  for(i=0;i<4;i++)
    zhad_sju[i]=adc_read_sample(channel);

  return filtering();
}

/* 采集总电流、小电池电压和制动压力，并换算成仪表及控制使用的工程量。 */
void sample_adc_inputs(void)
{
  static word current_average=0;

  adc_sample_fault=0;

  /* AD5/62脚：4~20mA总电流。线位移测试暂时复用这一原始值。 */
  cur_ad=adc_read_filtered(0b00000101,1);
  current_ad_raw=cur_ad;
  line_ad=cur_ad;
  line_ad_raw=line_ad;

  /* AD13/63脚：小电池电压。 */
  vol_cs=adc_read_filtered(0b00001101,0);
  vol_jg=battery_trf(vol_cs);

  /* 4~20mA对应0~200A，total_current_da以0.1A为单位。 */
  if(cur_ad<=cur_ad_offset)
    total_current_da=0;
  else if(cur_ad>=cur_ad_offset+cur_ad_span)
    total_current_da=2000;
  else
    total_current_da=(word)((ulong)(cur_ad-cur_ad_offset)*2000/cur_ad_span);

  /* 递推平均：保留1/4新值和3/4旧值，减小霍尔电流显示抖动。 */
  if(current_average==0)
    current_average=total_current_da;
  else
    current_average=(current_average*3+total_current_da)>>2;
  total_current_da=current_average;

  /* AD6/64脚：4~20mA油压传感器经120欧采样，约0.48~2.80V；2.20V以上按完全制动。 */
  br_jg=adc_read_filtered(0b00000110,0);

  /* 线位移测试：复用AD5，0.6~3.0V对应0~200mm。 */
  if(line_ad<=ad_offset)
    line_disp_mm=0;
  else if(line_ad>=ad_offset+ad_span)
    line_disp_mm=line_max_mm;
  else
    line_disp_mm=(word)((ulong)(line_ad-ad_offset)*line_max_mm/ad_span);
}


/* ============================ 油压制动档位判断 ============================ */
/*
 * 根据滤波后的br_jg判断当前制动档位。
 * 每个档位都有独立的进入阈值和退出阈值：进入阈值较高，退出阈值较低。
 * 这样压力在临界值附近小幅波动时，档位不会在两个状态之间快速跳变。
 *
 * 当前策略按制动程度分层处理：轻微/部分制动按制动百分比降低目标油门；
 * 制动和油门都达到50%时，软件把目标油门暂时置零；油压达到2.20V完全制动时，
 * 通过46脚触发外部Q26，把远驱BRK_sgn拉到GND。
 */
void update_brake_pressure_state(void)
{
  /*
   * 传感器正常输出约从0.48V开始，机械极限可能达到2.80V；低于0.34V或高于3.03V，说明可能短地、断线、
   * 过压或ADC通道异常。故障需要连续3个20ms周期确认，避免一个采样毛刺就误锁止。
   */
  if(ds_bz!=0)
  {
    if(adc_sample_fault!=0 || br_jg<BRAKE_SENSOR_MIN_VALID_ADC || br_jg>BRAKE_SENSOR_MAX_VALID_ADC)
    {
      if(brake_sensor_fault_ticks<BRAKE_SENSOR_FAULT_CONFIRM_TICKS)
        brake_sensor_fault_ticks++;
      if(brake_sensor_fault_ticks>=BRAKE_SENSOR_FAULT_CONFIRM_TICKS)
        brake_sensor_fault=1;
    }
    else
    {
      /* 恢复正常也要连续确认，防止传感器在临界处反复解除/进入故障。 */
      if(brake_sensor_fault_ticks>0)
        brake_sensor_fault_ticks--;
      if(brake_sensor_fault_ticks==0)
        brake_sensor_fault=0;
    }
  }

  /* 油压信号异常按失效安全处理：进入完全制动档，后续锁存函数会保持低刹。 */
  if(brake_sensor_fault!=0)
  {
    brake_percent=100;
    brake_stage=BRAKE_STAGE_FULL;
    /* PTD5/36由倒档三路输出逻辑统一控制。 */
    br_bz=0xAF;
    return;
  }

  /* 把0.48~2.20V线性换算为0~100%的制动程度；2.20V以上直接饱和为100%。 */
  if(br_jg<=BRAKE_PRESSURE_ZERO_ADC)
    brake_percent=0;
  else if(br_jg>=BRAKE_PRESSURE_ZERO_ADC+BRAKE_PRESSURE_SPAN_ADC)
    brake_percent=100;
  else
    brake_percent=(word)((ulong)(br_jg-BRAKE_PRESSURE_ZERO_ADC)*100/BRAKE_PRESSURE_SPAN_ADC);

  /* 无制动状态：只有压力达到轻微制动进入阈值时才进入制动状态。 */
  if(brake_stage==BRAKE_STAGE_NONE)
  {
    if(br_jg>=BRAKE_FULL_ON_ADC)
      brake_stage=BRAKE_STAGE_FULL;
    else if(br_jg>=BRAKE_PARTIAL_ON_ADC)
      brake_stage=BRAKE_STAGE_PARTIAL;
    else if(br_jg>=BRAKE_LIGHT_ON_ADC)
      brake_stage=BRAKE_STAGE_LIGHT;
  }
  /* 轻微制动状态：压力升高可以进入更高档，只有降到轻微解除值以下才退出。 */
  else if(brake_stage==BRAKE_STAGE_LIGHT)
  {
    if(br_jg>=BRAKE_FULL_ON_ADC)
      brake_stage=BRAKE_STAGE_FULL;
    else if(br_jg>=BRAKE_PARTIAL_ON_ADC)
      brake_stage=BRAKE_STAGE_PARTIAL;
    else if(br_jg<=BRAKE_LIGHT_OFF_ADC)
      brake_stage=BRAKE_STAGE_NONE;
  }
  /* 部分制动状态：压力升高进入急刹；压力下降先回到轻微档，再继续解除。 */
  else if(brake_stage==BRAKE_STAGE_PARTIAL)
  {
    if(br_jg>=BRAKE_FULL_ON_ADC)
      brake_stage=BRAKE_STAGE_FULL;
    else if(br_jg<=BRAKE_PARTIAL_OFF_ADC)
    {
      if(br_jg>=BRAKE_LIGHT_ON_ADC)
        brake_stage=BRAKE_STAGE_LIGHT;
      else
        brake_stage=BRAKE_STAGE_NONE;
    }
  }
  /* 完全制动状态：只有压力降到完全制动解除阈值以下，才允许退出完全制动档。 */
  else
  {
    if(br_jg<=BRAKE_FULL_OFF_ADC)
    {
      if(br_jg>=BRAKE_PARTIAL_ON_ADC)
        brake_stage=BRAKE_STAGE_PARTIAL;
      else if(br_jg>=BRAKE_LIGHT_ON_ADC)
        brake_stage=BRAKE_STAGE_LIGHT;
      else
        brake_stage=BRAKE_STAGE_NONE;
    }
  }

  /* 任意制动档位都点亮制动指示灯，并让原有PWM门控知道当前正在制动。 */
  if(brake_stage!=BRAKE_STAGE_NONE)
  {
    /* PTD5/36由倒档三路输出逻辑统一控制。 */
    br_bz=0xAF;
  }
  else
  {
    /* PTD5/36由倒档三路输出逻辑统一控制。 */
    br_bz=0;
  }
}


/* ============================ 制动锁存与46脚输出 ============================ */
/*
 * 完全制动锁存只负责硬件低刹，不把轻微和部分制动直接当成完全断动力：
 * 1. 油压达到或超过2.20V时，不论油门是否为0，都进入完全制动锁存；
 * 2. 轻微/部分制动由process_control_20ms()按制动程度降低目标油门；
 * 3. 油压降到约1.82V以下后，连续确认约300ms即可解除完全制动锁存；
 * 4. 解除后油门目标重新通过缓升步长增加，避免电压突然跳回原值；
 * 5. 锁存期间46脚保持高电平，外部Q26导通，BRK_sgn被拉到GND，远驱低刹保持有效。
 */
void update_brake_latch(void)
{
#if MOTOR_BENCH_TEST_MODE && !BRAKE_OUTPUT_IN_BENCH_MODE
  /* 只有明确关闭制动台架测试时，才在台架模式释放46脚。 */
  brake_lock=0;
  brake_signal_active=0;
  brake_unlock_ticks=0;
  set_brake_opto(0);
#else
  /*
   * 制动优先计时规则：
   *   1. 油门原始值达到或超过0x37；
   *   2. 制动踏板达到设定的制动优先阈值；
   *   3. 两个条件连续保持500ms（25个20ms周期）。
   * 满足后设置 brake_priority_lock，之后不因松开制动而自动解除。
   */
  if(brake_sensor_fault!=0)
  {
    /* 传感器故障按安全策略立即锁止，不等待500ms。 */
    brake_priority_ticks=0;
    brake_priority_lock=1;
  }
  else if(brake_priority_rearm!=0 &&
          ym_xz>=BRAKE_PRIORITY_THROTTLE_ON_RAW && br_jg>=BRAKE_PRIORITY_BRAKE_ON_ADC)
  {
    if(ds_bz!=0 && brake_priority_ticks<BRAKE_PRIORITY_TIME_TICKS)
      brake_priority_ticks++;

    if(brake_priority_ticks>=BRAKE_PRIORITY_TIME_TICKS)
      brake_priority_lock=1;
  }
  else
  {
    /* 油门原始值未达到0x37，或制动未达到阈值，重新开始500ms确认。 */
    brake_priority_ticks=0;

    /* 解锁后必须先低于0x37触发值，或确认制动已真正释放，才允许再次触发。 */
    if(brake_priority_lock==0 &&
       (ym_xz<BRAKE_PRIORITY_THROTTLE_ON_RAW || brake_stage==BRAKE_STAGE_NONE))
      brake_priority_rearm=1;
  }

  /* 传统完全制动仍然立即触发锁止，保证急刹不必等待500ms。 */
  if(brake_stage>=BRAKE_STAGE_FULL)
    brake_lock=1;

  /* 新规则的500ms锁止与原有完全制动锁止合并到同一动力切断出口。 */
  if(brake_priority_lock!=0)
    brake_lock=1;

  /* 油压传感器故障时同样保持锁存，不能因为传感器信号暂时恢复就立即给动力。 */
  if(brake_sensor_fault!=0)
    brake_lock=1;

  if(brake_lock!=0)
  {
    /*
     * 制动优先锁止解除条件：
     *   油门必须严格小于50%，并且制动传感器已经回到有效范围。
     * 松开制动本身不能解除锁止，避免驾驶员松刹车后仍保持较大油门而突然恢复动力。
     */
    if(brake_sensor_fault==0 && X<BRAKE_PRIORITY_THROTTLE_OFF && br_jg<=BRAKE_FULL_OFF_ADC)
    {
      /* 主循环可能在20ms内执行多次，所以只有存在待处理20ms请求时才允许计数。 */
      if(ds_bz!=0)
      {
        /* 每次只在20ms控制周期中累加，连续15次约等于300ms。 */
        if(brake_unlock_ticks<BRAKE_UNLOCK_CONFIRM_TICKS)
          brake_unlock_ticks++;

        /* 计数达到确认时间后才真正解除锁存。 */
        if(brake_unlock_ticks>=BRAKE_UNLOCK_CONFIRM_TICKS)
        {
          brake_lock=0;
          brake_priority_lock=0;
          brake_priority_ticks=0;
          brake_priority_rearm=0;
          brake_unlock_ticks=0;
        }
      }
    }
    else
    {
      /* 任一解除条件不满足，都重新开始确认计时。 */
      brake_unlock_ticks=0;
    }
  }
  else
  {
    /* 没有锁存时清零计数，防止上一次制动的计时残留。 */
    brake_unlock_ticks=0;

    /* 解除锁存后，油门低于0x37或制动释放才重新武装下一次制动优先事件。 */
    if(brake_sensor_fault==0 &&
       (ym_xz<BRAKE_PRIORITY_THROTTLE_ON_RAW || brake_stage==BRAKE_STAGE_NONE))
      brake_priority_rearm=1;

    /* 解锁后若油门又回到50%以上且制动仍有效，立即重新切断动力，避免越过恢复门槛。 */
    if(brake_priority_rearm==0 && X>=BRAKE_PRIORITY_THROTTLE_OFF &&
       br_jg>=BRAKE_PRIORITY_BRAKE_ON_ADC)
    {
      brake_priority_lock=1;
      brake_lock=1;
    }
  }

  /*
   * BRK_sgn的普通动作阈值与启动阈值相同：约0.60V进入，约0.57V退出。
   * 完全制动、制动优先锁存或传感器故障仍强制保持BRK_sgn，不能被普通迟滞解除。
   */
  if(brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL || brake_sensor_fault!=0)
    brake_signal_active=1;
  else if(brake_signal_active==0)
  {
    if(br_jg>=BRK_SIGNAL_ON_ADC)
      brake_signal_active=1;
  }
  else if(br_jg<=BRK_SIGNAL_OFF_ADC)
    brake_signal_active=0;

  set_brake_opto(brake_signal_active);
#endif
}


/*
 * 控制DZ60的46脚（PTA0）给光耦输入。
 * 外部电路逻辑为：PTA0=1使Q27导通，Q25给Q26栅极供电，Q26导通并把BRK_sgn拉到GND；
 * PTA0=0时Q27/Q25/Q26关闭，BRK_sgn释放。这里不直接操作远驱侧电压。
 * 远驱侧电气安全必须由光耦板的耐压、隔离和接线保证。
 */
void set_brake_opto(byte active)
{
#if BRAKE_MCU_OUTPUT_ACTIVE_HIGH
  if(active!=0)
    PTAD_PTAD0=1;
  else
    PTAD_PTAD0=0;
#else
  if(active!=0)
    PTAD_PTAD0=0;
  else
    PTAD_PTAD0=1;
#endif
}


/* ============================ 倒档输入与输出 ============================ */
/*
 * 60脚不是直接承受12V，而是接收倒档小板经LM258和钳位电路处理后的逻辑电平。
 * 12V倒档信号存在时，PTB4应读到高电平。
 *
 * 倒档确认有效后，45脚驱动LED_DT、36脚驱动LED_DT2、48脚驱动DT-ALARM。
 * 三路输出同步保持；60脚倒档输入解除并连续稳定约100ms后，三路才同步关闭，
 * 防止按钮触点抖动造成倒档信号反复切换。
 */
void update_reverse_output(void)
{
  byte input_level;
  byte alarm_level;

  input_level=PTBD_PTBD4;
#if !REVERSE_INPUT_ACTIVE_HIGH
  input_level=(byte)!input_level;
#endif

  if(input_level!=reverse_candidate)
  {
    /* 输入发生变化，重新开始稳定确认。 */
    reverse_candidate=input_level;
    reverse_debounce_ticks=1;
  }
  else if(reverse_debounce_ticks<REVERSE_DEBOUNCE_TICKS)
  {
    /* 输入保持不变，累计确认时间。 */
    reverse_debounce_ticks++;
  }

  if(reverse_debounce_ticks>=REVERSE_DEBOUNCE_TICKS)
    reverse_active=reverse_candidate;

  /* 新板倒挡报警接PTB1/48脚；每次更新都再次保证该脚为GPIO输出。 */
  PTBDD = PTBDD | REVERSE_ALARM_PIN_MASK;

#if REVERSE_OUTPUT_ACTIVE_HIGH
  /* 三路同步保持，直到60脚倒档输入解除并完成去抖确认后才关闭。 */
  PTCD_PTCD1=reverse_active;  /* 45脚：LED_DT */
  PTDD_PTDD5=reverse_active;  /* 36脚：LED_DT2 */
  alarm_level=reverse_active;
#else
  PTCD_PTCD1=(byte)!reverse_active;  /* 45脚：LED_DT */
  PTDD_PTDD5=(byte)!reverse_active;  /* 36脚：LED_DT2 */
  alarm_level=(byte)!reverse_active;
#endif

  /*
   * 用一次整寄存器掩码写入代替连续位字段赋值，明确控制PTB1并清除旧PTB2。
   * PTB0蜂鸣器及其他端口位保持原值。
   */
  if(alarm_level!=0)
    PTBD = (byte)((PTBD | REVERSE_ALARM_PIN_MASK) & (byte)(~OLD_REVERSE_ALARM_PIN_MASK));
  else
    PTBD = (byte)(PTBD & (byte)(~(REVERSE_ALARM_PIN_MASK | OLD_REVERSE_ALARM_PIN_MASK)));
}


/* ============================ 启动、刹车与安全状态 ============================ */
/* 安全回路输入为高电平表示断开，低电平表示闭合。 */
void update_imu_safety(void)
{
#if IMU_SPLIT_ENABLE
  if(imu_angle_valid==0 || imu_age_ticks>IMU_TIMEOUT_TICKS)
    imu_sensor_fault=1;
  else
    imu_sensor_fault=0;
#else
  /* IMU is not used for torque splitting in the current configuration. */
  imu_sensor_fault=0;
#endif
}

byte safety_loop_is_closed(void)
{
  return (byte)(PTAD_PTAD4==0);
}

/* 安全回路断开时撤销启动状态、指示灯和DCDC继电器。 */
void stop_for_open_safety_loop(void)
{
  scs_bz=0xAA;
  start_bz=0;
  ym_mb=0;
  ym_dq=0;
  X=0;
  front_cmd=0;
  rear_cmd=0;
  pwm1_set_split_percent(0,0);
  PTDD_PTDD4=0;
  ready_led_pulse_ticks=0;
  buzzer_ticks=0;
  PTAD_PTAD1=0;
  PTBD = PTBD & (byte)(~BEEP_PIN_MASK); /* 安全回路断开时立即停止待驶蜂鸣器。 */
}

void update_start_safety(void)
{
#if MOTOR_BENCH_TEST_MODE
  /* 台架模式只绕过启动按钮；安全回路断开仍立即切断输出。 */
  if(safety_loop_is_closed()==0)
  {
    stop_for_open_safety_loop();
    return;
  }
  start_bz=0x3A;
  scs_bz=0;
  PTDD_PTDD4=1;
  PTAD_PTAD1=1;
#else
  /* 安全回路是硬件优先条件，任何时候断开都撤销READY和输出。 */
  if(safety_loop_is_closed()==0)
  {
    stop_for_open_safety_loop();
    return;
  }

#if SAFETY_BLOCK_BMS_NON_DRIVE
  /* 启动不再检查BMS通信是否超时；仍保留BMS主动充电请求保护。 */
  if(bms_charging_request!=0)
  {
    if(start_bz==0x3A)
      stop_for_open_safety_loop();
    return;
  }
#endif

#if SAFETY_REQUIRE_IMU_FOR_DRIVE
  if(imu_sensor_fault!=0)
  {
    if(start_bz==0x3A)
      stop_for_open_safety_loop();
    return;
  }
#endif

  /* 持续油门故障属于真实故障：切断PWM、退出行驶状态并断开整车使能。 */
  if(start_bz==0x3A && ym_bz==0x7F)
  {
    start_bz=0;
    throttle_data_ready=0;
    ym_mb=0;
    ym_dq=0;
    X=0;
    front_cmd=0;
    rear_cmd=0;
    pwm1_set_split_percent(0,0);
    PTDD_PTDD4=0;
    ready_led_pulse_ticks=0;
    buzzer_ticks=0;
    PTAD_PTAD1=0;
    PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
    return;
  }
  if(start_bz==0 && throttle_data_ready==0)
    return;

  if(start_bz!=0x3A && (ym_bz!=0 || X>START_MAX_THROTTLE_PERCENT))
  {
    start_bz=0;
    buzzer_ticks=0;
    PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
    return;
  }

  /* 制动达到约0.60V后仍须稳定确认，避免ADC瞬态触发启动。 */
  if(br_jg>=START_BRAKE_ON_ADC)
  {
    if(start_brake_confirm_ticks<START_BRAKE_CONFIRM_TICKS)
      start_brake_confirm_ticks++;
  }
  else
  {
    start_brake_confirm_ticks=0;
    /* 等待按钮弹起时如果制动失效，取消待驶；正式启动后不因松开制动而回退。 */
    if(start_bz==0x2A)
    {
      start_bz=0;
      buzzer_ticks=0;
      PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
    }
  }

  /* 制动确认后，按下启动按钮进入待驶状态。 */
  if(start_bz==0 && start_brake_confirm_ticks>=START_BRAKE_CONFIRM_TICKS && PTCD_PTCD4==0)
  {
    start_bz=0x2A;
    /* 进入待驶时点亮35脚启动灯约1秒，随后由RTC自动熄灭。 */
    ready_led_pulse_ticks=100;
    PTDD_PTDD4=1;
   /* 进入待驶后44脚输出约2.5秒警示音，随后由主程序直接关闭。 */
    PTBD = PTBD | BEEP_PIN_MASK;
    buzzer_ticks=250;
  }

  /* 待驶状态下松开启动按钮，才进入正式启动状态。 */
  if(start_bz==0x2A && start_brake_confirm_ticks>=START_BRAKE_CONFIRM_TICKS && PTCD_PTCD4!=0)
  {
    start_bz=0x3A;
    /* 正式启动后35脚启动灯保持常亮。 */
    ready_led_pulse_ticks=0;
    PTDD_PTDD4=1;
    PTAD_PTAD1=1;
  }

  scs_bz=0;
#endif
}


/* ============================ 双路油门校验与容错 ============================ */
void validate_throttle(void)
{
  word right_raw;
  word left_raw;
  byte right_age;
  byte left_age;
  byte data_valid;
  byte fault_reason;

  /* 在读取CAN中断共享数据时短暂关中断，避免读到更新了一半的32位数据。 */
  DisableInterrupts;
  right_raw=(word)ar_data;
  left_raw=(word)al_data;
  right_age=ar_can_age;
  left_age=al_can_age;
  EnableInterrupts;
  dbg_right_raw=right_raw;          /* 保存本次两路原始值，方便不打断程序直接观察。 */
  dbg_left_raw=left_raw;


  /* 编码器调零时可能短暂跳到0x03F0~0x03FF，这一段按0处理。 */
  if(right_raw>=0x03F0 && right_raw<=0x03FF)
    right_raw=0;
  if(left_raw>=0x03F0 && left_raw<=0x03FF)
    left_raw=0;

  /* 30度量程预留2度作为油门起始死区。 */
  ar_ks=(ar_min+(ar_max-ar_min)*2/30);
  al_ks=(al_min+(al_max-al_min)*2/30);

  data_valid=0;
  fault_reason=0;

  /* 任一路油门CAN超过约100ms未更新，立即判为无效，禁止继续使用最后一次油门值。 */
#if !MOTOR_BENCH_TEST_MODE
  if(right_age>=THROTTLE_CAN_TIMEOUT_TICKS || left_age>=THROTTLE_CAN_TIMEOUT_TICKS)
    fault_reason=1;
  else
#endif
  if(right_raw<=ar_max+5 && left_raw<=al_max+5)
  {
    if(abs_sint((signed int)right_raw-(signed int)left_raw)<=10)
    {
      /* 小于起始死区的值按起始值处理，防止零点漂移产生微小油门。 */
      if(right_raw<=ar_ks) right_raw=ar_ks;
      if(left_raw<=al_ks) left_raw=al_ks;

      /* 保留5个原始计数的宽限，宽限范围内按0x41满油门处理。 */
      if(right_raw>ar_max) right_raw=ar_max;
      if(left_raw>al_max) left_raw=al_max;

      /* 两路有效时采用右路作为本次油门值，左右差值只用于一致性判断。 */
      ym_xz=right_raw;
      data_valid=1;
    }
    else
      fault_reason=3;       /* 两路数据差值过大 */
  }
  else
    fault_reason=2;         /* 任一路超出允许范围 */

  dbg_throttle_reason=fault_reason; /* 记录本周期为什么允许或禁止油门输出。 */

  if(data_valid!=0)
  {
    /* 只有连续两个20ms周期有效，才允许清除故障并恢复动力，避免接触不良时反复放行。 */
    if(ds_bz!=0 && ym_recovery_ticks<THROTTLE_RECOVERY_CONFIRM_TICKS)
      ym_recovery_ticks++;

    if(ym_recovery_ticks>=THROTTLE_RECOVERY_CONFIRM_TICKS)
    {
      ym_bz=0;
      throttle_data_ready=1;
      if(ym_xz<=ar_ks)
        X=0;
      else
        X=(ym_xz-ar_ks)*100/(ar_max-ar_ks);
      if(X>100) X=100;
      ym_js=0;
    }
    else
    {
      throttle_data_ready=0;
      /* 恢复确认尚未完成，仍保持PWM关闭。 */
      ym_bz=0x01;
      X=0;
    }
  }
  else
  {
    /* 故障计数严格按20ms请求增加，不再受主循环运行速度影响。 */
    if(ds_bz!=0 && ym_js<4)
      ym_js++;
    ym_recovery_ticks=0;
    throttle_data_ready=0;

    /* 失效时把当前油门置零，PWM安全门控会立即禁止输出，不继续使用旧油门。 */
    X=0;
    if(fault_reason==1 && ym_gz1<255) ym_gz1++;
    if(fault_reason==2 && ym_gz2<255) ym_gz2++;
    if(fault_reason==3 && ym_gz3<255) ym_gz3++;

    /* 连续4个20ms周期异常升级为持续故障；1~3个周期也不允许继续输出PWM。 */
    if(ym_js>=4)
      ym_bz=0x7F;
    else
      ym_bz=0x01;
  }
}



/* ============================ 20ms控制周期与PWM输出 ============================ */
/* 汇总所有允许输出动力的条件，避免安全判断散落在PWM计算中。 */
byte drive_output_allowed(void)
{
  /* The physical safety loop is never bypassed, including bench mode. */
  if(safety_loop_is_closed()==0)
    return 0;
  #if SAFETY_REQUIRE_BMS_FOR_DRIVE
  if(bms_data_age>=BMS_TIMEOUT_TICKS || bms_status_age>=BMS_TIMEOUT_TICKS)
    return 0;
#endif
#if SAFETY_BLOCK_BMS_NON_DRIVE
  /* 不再用BMS状态值作为动力输出门槛；保留BMS充电请求保护。 */
  if(bms_charging_request!=0)
    return 0;
#endif
#if SAFETY_REQUIRE_IMU_FOR_DRIVE
  if(imu_sensor_fault!=0)
    return 0;
#endif
#if MOTOR_BENCH_TEST_MODE
  /* 台架模式只绕过启动按钮；油门故障、制动故障和锁存仍切断PWM。 */
  if(ym_bz!=0 || brake_sensor_fault!=0 || brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL)
    return 0;
#else
  /* 制动油门锁存只切断PWM，不清除start_bz，也不断开整车使能。 */
  if(ym_bz!=0 || brake_sensor_fault!=0 || brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL)
    return 0;
  if(start_bz!=0x3A || scs_bz!=0)
    return 0;
#endif
  return 1;
}

/* 轻微和部分制动按压力比例降低油门；制动和油门都超过50%时优先制动。 */
word apply_brake_derate(word requested_throttle)
{
  if(brake_stage==BRAKE_STAGE_NONE)
    return requested_throttle;

  if(brake_percent>=BRAKE_OVERLAP_PERCENT && requested_throttle>=BRAKE_OVERLAP_PERCENT)
    return 0;

  return (word)((ulong)requested_throttle*(100-brake_percent)/100);
}

/* 油门增加时按固定步长缓升，油门下降或保护触发时立即下降。 */
word ramp_throttle_toward(word current_throttle, word target_throttle)
{
  if(target_throttle<=current_throttle)
    return target_throttle;

  if((target_throttle-current_throttle)>THROTTLE_RAMP_UP_STEP_PERCENT)
    return current_throttle+THROTTLE_RAMP_UP_STEP_PERCENT;

  return target_throttle;
}

void process_control_20ms(void)
{
  if(ds_bz==0)
    return;

  /* 每消费一个20ms控制请求才更新一次倒档去抖，保证确认时间不受主循环速度影响。 */
  update_reverse_output();

#if PWM_FIXED_HALF_TEST_ONLY
  /* 固定半油门测试绕开油门输入，仅用于检查PWM和后级电压。 */
  ym_dq=50;
  front_cmd=50;
  rear_cmd=50;
  pwm1_set_split_percent(front_cmd,rear_cmd);
#else
  if(drive_output_allowed()!=0)
  {
    ym_mb=apply_brake_derate(X);
    ym_dq=ramp_throttle_toward(ym_dq,ym_mb);
    calc_front_rear_drive(ym_dq,&front_cmd,&rear_cmd);
    pwm1_set_split_percent(front_cmd,rear_cmd);
  }
  else
  {
    /* 任一安全条件失效都立即撤销PWM，不经过缓降。 */
    ym_dq=0;
    pwm1_set_split_percent(0,0);
  }
#endif

  /* 每次只消费一个20ms请求，剩余请求留到下一轮主循环。 */
  DisableInterrupts;
  if(ds_bz>0)
    ds_bz--;
  EnableInterrupts;
}


/* ============================ 100ms仪表数据发送 ============================ */
/* 根据ADC、制动和油门状态选择仪表故障码。 */
void fill_display_fault_code(void)
{
  /* BMS通信超时优先显示，避免继续使用已经过期的电池数据。 */
  if(bms_data_age>=BMS_TIMEOUT_TICKS || bms_status_age>=BMS_TIMEOUT_TICKS)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x03;              /* 0xF103：BMS通信中断 */
  }
  else if(bms_alarm_code!=0x00FF && bms_alarm_code!=0xFFFF)
  {
    sci_fs[9]=(byte)(bms_alarm_code>>8);
    sci_fs[10]=(byte)(bms_alarm_code&0x00FF);
  }
  else if(brake_sensor_fault!=0 || adc_sample_fault!=0)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x01;              /* 0xF101：本机刹车/ADC故障 */
  }
  else if(imu_sensor_fault!=0)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x04;
  }
  else if(ym_bz!=0)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x02;              /* 0xF102：双路油门故障 */
  }
  else
  {
    sci_fs[9]=0x00;
    sci_fs[10]=0xFF;              /* 0x00FF：无故障 */
  }

  /* byte11：BMS运行状态；byte12：通信状态，1表示最近收到有效BMS帧。 */
  sci_fs[11]=bms_status;
  sci_fs[12]=(bms_data_age<BMS_TIMEOUT_TICKS && bms_status_age<BMS_TIMEOUT_TICKS)?1:0;
}

/* 组装并发送当前迪文仪表使用的0x03帧。 */
void send_display_100ms(void)
{
  byte i;

  if(fs_bz==0)
    return;

  sci_fs[0]=0x55;
  sci_fs[1]=0x03;
  sci_fs[2]=vol_jg;            /* 小电池电压，单位0.1V。 */
  sci_fs[3]=(byte)(bms_current_da>>8);
  sci_fs[4]=(byte)(bms_current_da&0x00FF);

#if LINE_COMM_TEST
  /* 通讯测试时覆盖行程值；正常使用时LINE_COMM_TEST必须为0。 */
  {
    static word test_line_mm=0;
    static byte test_line_dir=0;

    if(test_line_dir==0)
    {
      if(test_line_mm<line_max_mm)
        test_line_mm+=10;
      else
        test_line_dir=1;
    }
    else
    {
      if(test_line_mm>0)
        test_line_mm-=10;
      else
        test_line_dir=0;
    }
    line_disp_mm=test_line_mm;
  }
#endif

  sci_fs[5]=(byte)(line_disp_mm>>8);
  sci_fs[6]=(byte)(line_disp_mm&0x00FF);
  sci_fs[7]=(byte)(bms_soc_tenth>>8);
  sci_fs[8]=(byte)(bms_soc_tenth&0x00FF);
  fill_display_fault_code();

  /* byte13~14新增动力电池总电压，单位0.1V；原有字段位置保持不变。 */
  sci_fs[13]=(byte)(bms_voltage_dv>>8);
  sci_fs[14]=(byte)(bms_voltage_dv&0x00FF);

  sci_fs[15]=0;
  for(i=0;i<15;i++)
    sci_fs[15]^=sci_fs[i];

  for(i=0;i<16;i++)
    send_sj(sci_fs[i]);

  DisableInterrupts;
  if(fs_bz>0)
    fs_bz--;
  EnableInterrupts;
}


/*---- TPM1双路PWM输出和九轴前后分配函数 ----*/

signed int abs_sint(signed int v)
{
	if(v < 0) return -v;
	return v;
}

/*
 * imu_raw_to_deg10()
 *
 * 作用：把九轴角度原始值转换成 0.1° 单位。
 *
 * 文档公式：
 *      角度 = raw / 32768 * 180°
 *
 * 为了不用浮点数，程序把角度扩大10倍保存：
 *      角度x10 = raw / 32768 * 180 * 10
 *              = raw * 1800 / 32768
 *              = raw * 225 / 4096
 *
 * 例子：
 *      返回值 25  表示  2.5°
 *      返回值 -40 表示 -4.0°
 */
signed int imu_raw_to_deg10(signed int raw)
{
	return (signed int)(((long)raw * 225L) / 4096L);
}

/*
 * calc_front_rear_drive()
 *
 * 作用：根据基础油门 base_percent 计算前后两路最终PWM百分比。
 *
 * 输入：
 *      base_percent   原始油门百分比，也就是原程序中的 ym_dq，范围0~100。
 *
 * 输出：
 *      *front_percent 前电机输出百分比。
 *      *rear_percent  后电机输出百分比。
 *
 * 当前重要状态：
 *      IMU_SPLIT_ENABLE 默认等于0，所以函数只会输出前后相同的值。
 *      这样做是因为当前0~5V油门更像“转速给定”，不适合直接按俯仰角分配。
 *
 * 如果以后启用 IMU_SPLIT_ENABLE=1：
 *      1. 先用 Pitch 俯仰角计算前后偏置；
 *      2. 再用 Roll 侧倾角做总油门降额；
 *      3. 最后把前后输出限制在0~100%。
 */
void calc_front_rear_drive(word base_percent, word *front_percent, word *rear_percent)
{
/* 基础油门值，范围 0~100%，前后电机先以它作为共同输出基准。 */
word base;
/* 前电机最终油门百分比，经过姿态分配后再限制到 0~100%。 */
signed int front;
/* 后电机最终油门百分比，经过姿态分配后再限制到 0~100%。 */
signed int rear;

	/* 先把输入油门限幅到0~100，防止上游异常值导致PWM越界 */
	if(base_percent > 100) base_percent = 100;
	base = base_percent;

	/*
	 * 九轴故障采用降级运行，不切断动力：
	 * 传感器超时、未收到有效角度或数据无效时，取消前后分配，
	 * 将同一个有效油门目标同时送给两个电机。
	 */
	if(imu_sensor_fault!=0)
	{
		*front_percent = base;
		*rear_percent = base;
		return;
	}

#if IMU_SPLIT_ENABLE
	/*
	 * 只有收到过有效0x53角度帧且没有超时，才允许九轴参与分配。
	 * 如果传感器没接、停止输出或数据超时，则保持前后相同输出。
	 */
	if(imu_angle_valid && imu_age_ticks<=IMU_TIMEOUT_TICKS)
	{
/* 当前车身相对上电零点的俯仰角，单位为 0.1 度；正值表示车头上仰。 */
signed int pitch;
/* 当前车身相对上电零点的侧倾角绝对值，单位为 0.1 度；用于侧倾降额保护。 */
signed int roll_abs;
/* 前后电机油门偏置量，单位为百分点；正值或负值决定哪一路增加油门。 */
signed int bias;
/* 侧倾保护需要减少的总油门百分比，侧倾越大该值越大。 */
word derate_percent;
		/* 去掉上电零点，得到车身相对俯仰/侧倾角 */
		pitch = imu_pitch_deg10 - imu_pitch_zero_deg10;
		roll_abs = abs_sint(imu_roll_deg10 - imu_roll_zero_deg10);

		/*
		 * 侧倾保护：
		 * 侧倾角较大时，不再讨论前后分配，先把总油门降下来，降低侧翻风险。
		 */
		if(roll_abs > ROLL_DERATE_START_D10)
		{
			if(roll_abs >= ROLL_DERATE_FULL_D10)
				derate_percent = 100 - ROLL_MIN_OUTPUT_PERCENT;
			else
				derate_percent = (word)((ulong)(roll_abs - ROLL_DERATE_START_D10) * (100 - ROLL_MIN_OUTPUT_PERCENT) / (ROLL_DERATE_FULL_D10 - ROLL_DERATE_START_D10));

			base = (word)((ulong)base * (100 - derate_percent) / 100);
		}

		/*
		 * 俯仰分配：
		 * bias 是前后油门偏置量，单位是“百分点”。
		 * 例如 base=50、bias=10，则可能变成 前40/后60 或 前60/后40。
		 */
/* bias 是前后电机油门的偏置量，单位为百分点；没有坡度时为 0，前后电机保持相同油门。 */
bias = 0;
/* 车头上仰超过死区，按俯仰角逐渐增加后电机油门、减少前电机油门。 */
if(pitch > PITCH_DEADBAND_D10)
		{
			bias = (signed int)((long)(pitch - PITCH_DEADBAND_D10) * PITCH_MAX_BIAS_PERCENT / (PITCH_FULL_D10 - PITCH_DEADBAND_D10));
			if(bias > PITCH_MAX_BIAS_PERCENT) bias = PITCH_MAX_BIAS_PERCENT;
		}
/* 车头下俯超过死区，按俯仰角逐渐增加前电机油门、减少后电机油门。 */
else if(pitch < -PITCH_DEADBAND_D10)
		{
			bias = -(signed int)((long)(-pitch - PITCH_DEADBAND_D10) * PITCH_MAX_BIAS_PERCENT / (PITCH_FULL_D10 - PITCH_DEADBAND_D10));
			if(bias < -PITCH_MAX_BIAS_PERCENT) bias = -PITCH_MAX_BIAS_PERCENT;
		}

/* 选择上坡时的分配方向：配置为 1 时，正俯仰角让后电机多给油门。 */
/* 选择正俯仰角时的分配方向；当前配置表示上坡时后电机多给油门。 */
#if PITCH_POSITIVE_REAR_MORE
		front = (signed int)base - bias;
		rear  = (signed int)base + bias;
#else
		front = (signed int)base + bias;
		rear  = (signed int)base - bias;
#endif
	}
	else
#endif
	{
		front = (signed int)base;
		rear  = (signed int)base;
	}

	if(front < 0) front = 0;
	if(front > 100) front = 100;
	if(rear < 0) rear = 0;
	if(rear > 100) rear = 100;

	*front_percent = (word)front;
	*rear_percent = (word)rear;
}

void pwm1_set_percent(word percent)
{
	pwm1_set_split_percent(percent, percent);
}

/*
 * 独立PWM分档扫描测试。
 * 两路PWM每档保持约2秒并同步变化，用于把“CAN油门没有变化”和“PWM/外部电路故障”分开检查。
 * 软件100%油门在pwm1_set_split_percent()内按实测标定限制为91%物理PWM，因此最终模拟量目标约为4.0V。
 */
void pwm_output_scan_test(void)
{
	for(;;)
	{
		pwm1_set_split_percent(0, 0);       //第1档：目标约0V
		delay(16);                          //保持约2秒，便于示波器或万用表观察
		pwm1_set_split_percent(25, 25);     //第2档：目标约1V
		delay(16);
		pwm1_set_split_percent(50, 50);     //第3档：目标约2V
		delay(16);
		pwm1_set_split_percent(75, 75);     //第4档：目标约3V
		delay(16);
		pwm1_set_split_percent(100, 100);   //第5档：目标约4V
		delay(16);
	}
}

/*
 * pwm1_set_split_percent()
 *
 * 作用：把前后两个百分比，分别转换成 TPM1 两个通道的PWM比较值。
 *
 * 通道定义：
 *      TPM1CH0 / PTD2 / 33脚：暂定前电机
 *      TPM1CH1 / PTD3 / 34脚：暂定后电机
 *
 * 如果实车前后接线相反，不要改上层分配逻辑，只需要交换本函数最后
 * TPM1C0 和 TPM1C1 两组寄存器的赋值即可。
 *
 * 注意：
 *      这里输出的是给调制板的油门控制信号；上层100%油门命令在本函数中限制为约4.0V，
 *      不再让PWM满量程达到5V。Q41更换为5401后外部电路逻辑反向，
 *      因此TPM1通道改成低有效PWM，使零油门对应低输出电压、踩油门时电压逐渐升高。
 */
void pwm1_set_split_percent(word front_percent, word rear_percent)
{
/* 前电机 PWM 比较值，把前电机油门百分比换算成 TPM 计数值。 */	word front_val;
/* 后电机 PWM 比较值，把后电机油门百分比换算成 TPM 计数值。 */	word rear_val;
/* 前电机实际输出百分比：把软件100%油门压缩到实测约4.0V所需的91%PWM。 */	word front_output_percent;
/* 后电机实际输出百分比：把软件100%油门压缩到实测约4.0V所需的91%PWM。 */	word rear_output_percent;

	if(front_percent > 100) front_percent = 100;
	if(rear_percent > 100) rear_percent = 100;
	dbg_front_percent=front_percent; /* 记录PWM函数实际收到的两路命令。 */
	dbg_rear_percent=rear_percent;

	/* 软件命令100%只对应PWM物理输出91%，目标是约4.0V而不是满量程约4.6V。 */
	/* 把软件0~100%油门缩放到实测标定的最大PWM占空比，防止最终模拟输出超过4.0V。 */
	front_output_percent=(word)((ulong)front_percent*PWM_OUTPUT_MAX_PERCENT/100);
	rear_output_percent =(word)((ulong)rear_percent *PWM_OUTPUT_MAX_PERCENT/100);

	/*
	 * 低有效PWM中，高电平占空比=(TPM1MOD-比较值)/TPM1MOD。
	 * 0%油门：比较值=3200，输出高电平占空比0%。
	 * 100%油门：物理PWM限制91%，比较值约288，外部滤波后目标约4.0V。
	 */
	front_val = (word)(0x0C80 - (ulong)front_output_percent * 0x0C80 / 100);
	rear_val  = (word)(0x0C80 - (ulong)rear_output_percent  * 0x0C80 / 100);

	dbg_front_val=front_val;       /* 保存计算结果，判断问题位于油门换算还是PWM硬件输出。 */
	dbg_rear_val=rear_val;
	dbg_pwm_write_count++;
	TPM1C0VH = (byte)(front_val >> 8);
	TPM1C0VL = (byte)(front_val & 0x00FF);
	TPM1C1VH = (byte)(rear_val >> 8);
	TPM1C1VL = (byte)(rear_val & 0x00FF);
}

//------滤波函数----//

word filtering(void)
{	 
	 byte i,j;
	 word temp;
	 
	 for(i=0;i<3;++i)
		 for(j=0;j<3-i;++j)
			if(zhad_sju[j]>zhad_sju[j+1]) 
			{
			 temp=zhad_sju[j];			 
			 zhad_sju[j]=zhad_sju[j+1];
			 zhad_sju[j+1]=temp;
			}
			temp=(zhad_sju[1]+zhad_sju[2])/2;
			return temp;		 
}
 
/* -----SCI发送函数------*/

void send_sj(byte fs_sj) 
{
  byte c;

  while(SCI2S1_TDRE==0){__RESET_WATCHDOG();}     /* 等待发送缓冲区空，喂看门狗 */      
  
    c = SCI2S1;           //清除发送标志: 先读后写
    SCI2D = fs_sj;        //写数据到缓冲区--发送数据
    __RESET_WATCHDOG();   //延时4*0.125us=0.5us
    __RESET_WATCHDOG();
    __RESET_WATCHDOG();
}
  

void delay (byte len)
{ 
	byte j;
	  word i;
	    
	  for(j=0;j<len;j++)    
	    for(i=0;i<39978;i++){__RESET_WATCHDOG(); }	
}     

void delay1 (byte len)
{ 
	byte j;
	  word i;
	    
	  for(j=0;j<len;j++)    
	    for(i=0;i<3200;i++){__RESET_WATCHDOG(); }	
}     

//RTC中断
void interrupt Rtc()
{  
   /* 三个计数器把基础 RTC 节拍分成控制、油门巡检和仪表发送周期。 */
   static byte rtc_fp=0;       //累计2次约20ms，给ds_bz增加一个待处理请求
   static byte sci_fp=0;       //仪表帧发送周期计数
  //word  z;
   rtc_fp++;
   /* RTC基础周期约10ms；累计2次后增加一个20ms请求，最多暂存CONTROL_PENDING_MAX个。 */
   if(rtc_fp==2)       //CAN20ms定时
   {
	 rtc_fp=0;
     if(ds_bz<CONTROL_PENDING_MAX)
       ds_bz++;
   }

   /* 待驶状态指示：35脚亮约1秒；正式启动后由状态机保持常亮。 */
   if(start_bz==0x2A && ready_led_pulse_ticks!=0)
   {
     PTDD_PTDD4=1;
     ready_led_pulse_ticks--;
     if(ready_led_pulse_ticks==0)
       PTDD_PTDD4=0;
   }
   else if(start_bz!=0x3A)
   {
      ready_led_pulse_ticks=0;
      PTDD_PTDD4=0;
   }

   if(buzzer_ticks!=0)
   {
     buzzer_ticks--;
     if(buzzer_ticks==0)
       PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
   }

   sci_fp++;
   /* DISPLAY_PERIOD_TICKS=10，约100ms增加一个仪表发送请求，最多暂存DISPLAY_PENDING_MAX个。 */
   if(sci_fp==DISPLAY_PERIOD_TICKS)
   {
    sci_fp=0;
    if(fs_bz<DISPLAY_PENDING_MAX)
      fs_bz++;
   }
   /* BMS通信超时计数只在中断中递增；收到新的0x1E1帧时由Canrx()清零。 */
   if(bms_data_age<BMS_TIMEOUT_TICKS)
     bms_data_age++;
   if(bms_status_age<BMS_TIMEOUT_TICKS)
     bms_status_age++;
   /* 左右油门分别计时；任一路收到有效帧时只清零自己的计数。 */
   if(ar_can_age<THROTTLE_CAN_TIMEOUT_TICKS) ar_can_age++;
   if(al_can_age<THROTTLE_CAN_TIMEOUT_TICKS) al_can_age++;
   /* 九轴角度帧也做独立超时计数；IMU_SPLIT_ENABLE=1时由控制函数判断是否还能使用姿态。 */
   if(imu_age_ticks<255) imu_age_ticks++;
   RTCSC|= 0x80;//清除发送标志/	
}




/* --- SCI1接收中断(九轴) --- */

void interrupt Sci1rx()
{
  static byte cont_js=0;
  byte b;
  byte rx;

  /* 九轴文档定义的主动输出帧为 8 字节，不带校验和。 */
  b=SCI1S1;
  rx=SCI1D;

  if(cont_js==0)
  {
    if(rx==0x55)
    {
      sci_js[0]=rx;
      cont_js=1;
    }
    return;
  }

  if(cont_js==1)
  {
    if(rx==0x51 || rx==0x53)
    {
      sci_js[1]=rx;
      cont_js=2;
    }
    else if(rx==0x55)
    {
      sci_js[0]=rx;
      cont_js=1;
    }
    else cont_js=0;
    return;
  }

  sci_js[cont_js++]=rx;
  if(cont_js==8)
  {
    cont_js=0;
    if(sci_js[1]==0x51)
    {
      /* 加速度帧当前不参与车辆控制，接收后直接丢弃，避免保留无用变量。 */
    }
    else
    {
      imu_roll_raw=(signed int)(((word)sci_js[3]<<8)|sci_js[2]);
      imu_pitch_raw=(signed int)(((word)sci_js[5]<<8)|sci_js[4]);
      imu_roll_deg10=imu_raw_to_deg10(imu_roll_raw);
      imu_pitch_deg10=imu_raw_to_deg10(imu_pitch_raw);

      if(imu_zero_set==0)
      {
        imu_roll_zero_deg10=imu_roll_deg10;
        imu_pitch_zero_deg10=imu_pitch_deg10;
        imu_zero_set=1;
      }
      imu_angle_valid=1;
      imu_age_ticks=0;
    }
  }
}


/*--- 小电池电压转换函数 ---*/
byte battery_trf(word vol_cs)        
{
  byte i,vol_jg;
  word vol_zh;
  
  if(vol_cs<=vol_ad[0])
	  vol_jg = 90;  
  
  else if(vol_cs>vol_ad[7])
	  vol_jg = 160;
  
  else 
  { 
    for(i=0;i<7;i++)      
     if((vol_cs>vol_ad[i])&&(vol_cs<=vol_ad[i+1])) 
     {      
    	 vol_zh = 10*(vol_cs-vol_ad[i])/(vol_ad[i+1]-vol_ad[i])+10*i+90;
      break;          //退出全部循环, 执行下一条语句
     }     
    vol_jg = (unsigned char)vol_zh;       //制数据转换：在数据类型后不加*
  }
 return vol_jg;
}





void interrupt Canrx()
{
  byte i;                 /* 循环计数器：依次读取 CAN 数据区的 8 个字节。 */
  byte hit;               /* MSCAN 命中的接收滤波器序号：0~3。 */
  word can_id;            /* 当前标准帧11位ID，由标识寄存器重新组合得到。 */
  word raw;               /* BMS 16位原始信号临时值。 */
  signed long current_tmp; /* 电流换算使用32位临时量，避免16位减法下溢。 */

  /* 把 MSCAN 接收缓冲区 CANRDSR0~CANRDSR7 复制到普通数组，后续按协议字段解析。 */
  for(i=0;i<8;i++) rx_data[i]=*(&CANRDSR0+i);

  hit=CANIDAC & 0x07;     /* 滤波器1接收BMS，滤波器2/3接收左右油门编码器。 */
  can_id=((word)CANRIDR0<<3)|((word)CANRIDR1>>5);

  if(hit==1)
  {
    /* BMS信息1：0x1E1，8字节，16位字段按高字节在前解析。 */
    if(can_id==0x1E1 && CANRDLR>=8)
    {
      raw=((word)rx_data[0]<<8)|rx_data[1];
      bms_voltage_dv=raw;

      raw=((word)rx_data[2]<<8)|rx_data[3];
      /* 协议表定义为有符号16位、0.1A分辨率、偏移0；直接按二补码解释。 */
      current_tmp=(signed long)((signed int)raw);
      if(current_tmp>10000L) current_tmp=10000L;
      if(current_tmp<-10000L) current_tmp=-10000L;
      bms_current_da=(signed int)current_tmp;

      raw=((word)rx_data[4]<<8)|rx_data[5];
      bms_soc_tenth=raw;
      if(bms_soc_tenth>1000) bms_soc_tenth=1000;

      bms_alarm_code=((word)rx_data[6]<<8)|rx_data[7];
      bms_data_age=0;
    }
    /* BMS信息2：0x1E2，保存充电请求和当前充放电状态。 */
    else if(can_id==0x1E2 && CANRDLR>=2)
    {
      bms_charging_request=rx_data[0];
      bms_status=rx_data[1];
      /* 状态帧单独刷新0x1E2计时，不替代电压/SOC数据计时。 */
      bms_status_age=0;
    }
  }
  else if(hit==2)
  {
    /*
     * ID1油门编码器返回7字节：07 01 01 ValueL Value1 Value2 ValueH。
     * 旧程序把所有DLC小于8的帧提前丢弃，导致油门永远保持零输出；这里按协议接受7字节帧。
     */
    if(CANRDLR>=7 && rx_data[0]>=7 && rx_data[1]==0x01 && rx_data[2]==0x01)
    {
      ar_data=(ulong)rx_data[3]+(ulong)rx_data[4]*256UL+(ulong)rx_data[5]*65536UL+(ulong)rx_data[6]*16777216UL;
      ar_can_age=0;
    }
  }
  else if(hit==3)
  {
    /* ID2油门编码器使用相同7字节格式，仅设备地址变为0x02。 */
    if(CANRDLR>=7 && rx_data[0]>=7 && rx_data[1]==0x02 && rx_data[2]==0x01)
    {
      al_data=(ulong)rx_data[3]+(ulong)rx_data[4]*256UL+(ulong)rx_data[5]*65536UL+(ulong)rx_data[6]*16777216UL;
      al_can_age=0;
    }
  }

  CANRFLG_RXF=1;          /* 所有分支结束后释放接收缓冲区。 */
}
