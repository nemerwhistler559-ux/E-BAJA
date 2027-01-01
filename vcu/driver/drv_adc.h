/* drv_adc.h —— ADC 设备层：滤波采样与整车采样调度 */
#ifndef DRV_ADC_H
#define DRV_ADC_H

word adc_read_filtered(byte channel, byte discard_first);
void sample_adc_inputs(void);

#endif
