/* drv_pwm.c —— PWM 设备层：软件百分比 91% 上限标定 → TPM1 比较值（低有效 PWM）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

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
	Hal_Tpm1_SetCompare(0, front_val);
	Hal_Tpm1_SetCompare(1, rear_val);
}
