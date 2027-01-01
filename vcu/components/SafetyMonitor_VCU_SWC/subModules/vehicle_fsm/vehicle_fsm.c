/* vehicle_fsm.c —— [SafetyMonitor] 整车状态机（对标 Purdue main_module vehicle_fsm）：启动 0→0x2A 待驶→0x3A 启动、
 * 制动确认/按钮/安全回路联动、待驶灯(35脚)/蜂鸣器(44脚)计时（原 update_start_safety）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void VehicleFsm_Run(void)
{
#if MOTOR_BENCH_TEST_MODE
  /* 台架模式只绕过启动按钮；安全回路断开仍立即切断输出。 */
  if(Sdc_IsClosed()==0)
  {
    Sdc_EmergencyStop();
    return;
  }
  start_bz=0x3A;
  scs_bz=0;
  PTDD_PTDD4=1;
  PTAD_PTAD1=1;
#else
  /* 安全回路是硬件优先条件，任何时候断开都撤销READY和输出。 */
  if(Sdc_IsClosed()==0)
  {
    Sdc_EmergencyStop();
    return;
  }

#if SAFETY_BLOCK_BMS_NON_DRIVE
  /* 启动不再检查BMS通信是否超时；仍保留BMS主动充电请求保护。 */
  if(bms_charging_request!=0)
  {
    if(start_bz==0x3A)
      Sdc_EmergencyStop();
    return;
  }
#endif

#if SAFETY_REQUIRE_IMU_FOR_DRIVE
  if(imu_sensor_fault!=0)
  {
    if(start_bz==0x3A)
      Sdc_EmergencyStop();
    return;
  }
#endif

  /* 持续油门故障属于真实故障：切断PWM、退出行驶状态并断开整车使能。 */
  if(start_bz==0x3A && ym_bz==0x7F)
  {
    start_bz=0;
    throttle_data_ready=0;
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
    PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
    return;
  }
  if(start_bz==0 && throttle_data_ready==0)
    return;

  if(start_bz!=0x3A && (ym_bz!=0 || X>START_MAX_THROTTLE_PERCENT))
  {
    start_bz=0;
    buzzer_ticks=0;
    PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
    return;
  }

  /* 制动达到约0.60V后仍须稳定确认，避免ADC瞬态触发启动。 */
  if(br_jg>=START_BRAKE_ON_ADC)
  {
    if(start_brake_confirm_ticks<START_BRAKE_CONFIRM_TICKS)
      start_brake_confirm_ticks++;
  }
  else
  {
    start_brake_confirm_ticks=0;
    /* 等待按钮弹起时如果制动失效，取消待驶；正式启动后不因松开制动而回退。 */
    if(start_bz==0x2A)
    {
      start_bz=0;
      buzzer_ticks=0;
      PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
    }
  }

  /* 制动确认后，按下启动按钮进入待驶状态。 */
  if(start_bz==0 && start_brake_confirm_ticks>=START_BRAKE_CONFIRM_TICKS && PTCD_PTCD4==0)
  {
    start_bz=0x2A;
    /* 进入待驶时点亮35脚启动灯约1秒，随后由RTC自动熄灭。 */
    ready_led_pulse_ticks=100;
    PTDD_PTDD4=1;
   /* 进入待驶后44脚输出约2.5秒警示音，随后由主程序直接关闭。 */
    PTBD = PTBD | BEEP_PIN_MASK;
    buzzer_ticks=250;
  }

  /* 待驶状态下松开启动按钮，才进入正式启动状态。 */
  if(start_bz==0x2A && start_brake_confirm_ticks>=START_BRAKE_CONFIRM_TICKS && PTCD_PTCD4!=0)
  {
    start_bz=0x3A;
    /* 正式启动后35脚启动灯保持常亮。 */
    ready_led_pulse_ticks=0;
    PTDD_PTDD4=1;
    PTAD_PTAD1=1;
  }

  scs_bz=0;
#endif
}
