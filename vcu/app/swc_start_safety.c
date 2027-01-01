/* swc_start_safety.c —— 启动状态机（0→0x2A 待驶→0x3A 启动）、安全回路检查、待驶灯/蜂鸣器计时
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：应用层 SWC
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/* ============================ 启动、刹车与安全状态 ============================ */
/* 安全回路输入为高电平表示断开，低电平表示闭合。 */
void update_imu_safety(void)
{
#if IMU_SPLIT_ENABLE
  if(imu_angle_valid==0 || imu_age_ticks>IMU_TIMEOUT_TICKS)
    imu_sensor_fault=1;
  else
    imu_sensor_fault=0;
#else
  /* IMU is not used for torque splitting in the current configuration. */
  imu_sensor_fault=0;
#endif
}

byte safety_loop_is_closed(void)
{
  return (byte)(PTAD_PTAD4==0);
}

/* 安全回路断开时撤销启动状态、指示灯和DCDC继电器。 */
void stop_for_open_safety_loop(void)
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

void update_start_safety(void)
{
#if MOTOR_BENCH_TEST_MODE
  /* 台架模式只绕过启动按钮；安全回路断开仍立即切断输出。 */
  if(safety_loop_is_closed()==0)
  {
    stop_for_open_safety_loop();
    return;
  }
  start_bz=0x3A;
  scs_bz=0;
  PTDD_PTDD4=1;
  PTAD_PTAD1=1;
#else
  /* 安全回路是硬件优先条件，任何时候断开都撤销READY和输出。 */
  if(safety_loop_is_closed()==0)
  {
    stop_for_open_safety_loop();
    return;
  }

#if SAFETY_BLOCK_BMS_NON_DRIVE
  /* 启动不再检查BMS通信是否超时；仍保留BMS主动充电请求保护。 */
  if(bms_charging_request!=0)
  {
    if(start_bz==0x3A)
      stop_for_open_safety_loop();
    return;
  }
#endif

#if SAFETY_REQUIRE_IMU_FOR_DRIVE
  if(imu_sensor_fault!=0)
  {
    if(start_bz==0x3A)
      stop_for_open_safety_loop();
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
