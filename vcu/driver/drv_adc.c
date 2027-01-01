/* drv_adc.c —— ADC 设备层：4 次中值平均滤波采样 + 整车采样调度 sample_adc_inputs
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

word adc_read_filtered(byte channel, byte discard_first)
{
  byte i;

  if(discard_first!=0)
    (void)adc_read_sample(channel);

  for(i=0;i<4;i++)
    zhad_sju[i]=adc_read_sample(channel);

  return filtering();
}

/* sample_adc_inputs —— 四路 ADC 采样入口（换算部分已下沉到中间件 mid_convert/mid_filter） */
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

  /* 4~20mA对应0~200A，total_current_da以0.1A为单位：换算与1/4递推平均滤波下沉中间件。 */
  total_current_da=MID_CurrentAdcToDeciA(cur_ad);
  total_current_da=MID_FilterQuarter(&current_average,total_current_da);

  /* AD6/64脚：4~20mA油压传感器经120欧采样，约0.48~2.80V。 */
  br_jg=adc_read_filtered(0b00000110,0);

  /* 线位移测试：复用AD5，0.6~3.0V对应0~200mm。 */
  line_disp_mm=MID_LineAdcToMm(line_ad);
}
