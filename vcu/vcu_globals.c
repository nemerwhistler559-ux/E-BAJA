/* vcu_globals.c —— 全部全局变量与标定表（原文件 192-327 行原样迁出，段属性保持） */
#include <hidef.h>
#include "derivative.h"
#include "vcu_globals.h"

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
