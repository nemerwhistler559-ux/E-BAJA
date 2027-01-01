/* sensing.c —— [SigPro] 传感采集换算子模块：4 路 ADC 滤波采样 + 电流/线位移/小电池换算（原 sample_adc_inputs）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void Sensing_Run(void)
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
