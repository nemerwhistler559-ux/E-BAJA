/* hal_pwm.c —— TPM1 2.5kHz 双路 PWM：初始化/启动/比较值寄存器写
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void Hal_Tpm1_Init(void)
{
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
}

void Hal_Tpm1_Start(void)
{
	TPM1C0SC = 0x24;           //开启TPM1CH0低有效PWM：适配Q41更换为5401后反向的油门电压逻辑
	TPM1C1SC = 0x24;           //开启TPM1CH1低有效PWM：零油门输出低占空逻辑，踩油门时输出电压升高
	TPM1SC = 0x08;             //最后选择总线时钟、1分频并启动TPM1
}

void Hal_Tpm1_SetCompare(byte ch, word value)
{
  if(ch==0)
  {
    TPM1C0VH = (byte)(value >> 8);
    TPM1C0VL = (byte)(value & 0x00FF);
  }
  else
  {
    TPM1C1VH = (byte)(value >> 8);
    TPM1C1VL = (byte)(value & 0x00FF);
  }
}
