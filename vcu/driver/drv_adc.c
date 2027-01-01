/* drv_adc.c —— [driver] ADC 设备层：4 次中值平均滤波采样（原 adc_read_filtered）
 * 注：sample_adc_inputs 已迁至 components/SigPro_VCU_SWC/subModules/sensing。
 * E-BAJA vcu Phase-1.5
 */
#include <hidef.h>
#include "derivative.h"
#include "../vcu_api.h"

word adc_read_filtered(byte channel, byte discard_first)
{
  byte i;

  if(discard_first!=0)
    (void)adc_read_sample(channel);

  for(i=0;i<4;i++)
    zhad_sju[i]=adc_read_sample(channel);

  return filtering();
}
