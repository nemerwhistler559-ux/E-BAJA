/* sdc_monitor.c —— [SafetyMonitor] 安全回路监控（对标 Purdue main_module 的 SDC monitoring）：
 * 59脚安全回路闭合判断 + 回路断开时立即撤销启动状态/输出/指示灯/蜂鸣器（原 safety_loop_is_closed / stop_for_open_safety_loop）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

byte Sdc_IsClosed(void)
{
  return (byte)(PTAD_PTAD4==0);
}

void Sdc_EmergencyStop(void)
{
  scs_bz=0xAA;
  start_bz=0;
  ym_mb=0;
  ym_dq=0;
  X=0;
  front_cmd=0;
  rear_cmd=0;
  pwm1_set_split_percent(0,0);
  PTDD_PTDD4=0;
  ready_led_pulse_ticks=0;
  buzzer_ticks=0;
  PTAD_PTAD1=0;
  PTBD = PTBD & (byte)(~BEEP_PIN_MASK); /* 安全回路断开时立即停止待驶蜂鸣器。 */
}
