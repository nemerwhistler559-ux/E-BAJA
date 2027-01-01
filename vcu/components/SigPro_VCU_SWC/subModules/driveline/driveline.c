/* driveline.c —— [SigPro] 倒档输入消抖(约100ms) + 三路输出同步（45脚 LED_DT / 36脚 LED_DT2 / 48脚 DT-ALARM，原 update_reverse_output）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void Driveline_Run(void)
{
  byte input_level;
  byte alarm_level;

  input_level=PTBD_PTBD4;
#if !REVERSE_INPUT_ACTIVE_HIGH
  input_level=(byte)!input_level;
#endif

  if(input_level!=reverse_candidate)
  {
    /* 输入发生变化，重新开始稳定确认。 */
    reverse_candidate=input_level;
    reverse_debounce_ticks=1;
  }
  else if(reverse_debounce_ticks<REVERSE_DEBOUNCE_TICKS)
  {
    /* 输入保持不变，累计确认时间。 */
    reverse_debounce_ticks++;
  }

  if(reverse_debounce_ticks>=REVERSE_DEBOUNCE_TICKS)
    reverse_active=reverse_candidate;

  /* 新板倒挡报警接PTB1/48脚；每次更新都再次保证该脚为GPIO输出。 */
  PTBDD = PTBDD | REVERSE_ALARM_PIN_MASK;

#if REVERSE_OUTPUT_ACTIVE_HIGH
  /* 三路同步保持，直到60脚倒档输入解除并完成去抖确认后才关闭。 */
  PTCD_PTCD1=reverse_active;  /* 45脚：LED_DT */
  PTDD_PTDD5=reverse_active;  /* 36脚：LED_DT2 */
  alarm_level=reverse_active;
#else
  PTCD_PTCD1=(byte)!reverse_active;  /* 45脚：LED_DT */
  PTDD_PTDD5=(byte)!reverse_active;  /* 36脚：LED_DT2 */
  alarm_level=(byte)!reverse_active;
#endif

  /*
   * 用一次整寄存器掩码写入代替连续位字段赋值，明确控制PTB1并清除旧PTB2。
   * PTB0蜂鸣器及其他端口位保持原值。
   */
  if(alarm_level!=0)
    PTBD = (byte)((PTBD | REVERSE_ALARM_PIN_MASK) & (byte)(~OLD_REVERSE_ALARM_PIN_MASK));
  else
    PTBD = (byte)(PTBD & (byte)(~(REVERSE_ALARM_PIN_MASK | OLD_REVERSE_ALARM_PIN_MASK)));
}
