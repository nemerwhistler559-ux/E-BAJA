/* drv_pwm.h —— PWM 设备层：百分比 → TPM1 比较值 */
#ifndef DRV_PWM_H
#define DRV_PWM_H

void pwm1_set_percent(word percent);
void pwm1_set_split_percent(word front_percent, word rear_percent);
void pwm_output_scan_test(void);

#endif
