/* hal_adc.c —— ADC 通道/配置初始化 + 单次转换原始读（带超时，超时置 adc_sample_fault）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void Hal_Adc_Init(void)
{
	APCTL1=0b01100000;     //只开启AD5/62脚(CUR)和AD6/64脚(BRK)，关闭AD4以保留59脚PTA4数字输入功能
	APCTL2=0b00100000;     //将AD13开启，63管脚（小电池）
	APCTL3=0b00000000;     //
	ADCCFG=0b10011000;     //配置为低功耗，1分频，长采样时间，10位转换，总线时钟
}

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
