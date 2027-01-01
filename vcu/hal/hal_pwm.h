/* hal_pwm.h —— TPM1 两路 PWM 初始化与比较值寄存器写 */
#ifndef HAL_PWM_H
#define HAL_PWM_H

void Hal_Tpm1_Init(void);
void Hal_Tpm1_Start(void);
void Hal_Tpm1_SetCompare(byte ch, word value);

#endif
