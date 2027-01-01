/* hal_adc.h —— ADC 寄存器配置与原始采样 */
#ifndef HAL_ADC_H
#define HAL_ADC_H

void Hal_Adc_Init(void);
word adc_read_sample(byte channel);

#endif
