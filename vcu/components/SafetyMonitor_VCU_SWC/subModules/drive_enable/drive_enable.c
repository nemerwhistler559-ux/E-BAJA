/* drive_enable.c —— [SafetyMonitor] 驱动输出允许仲裁：安全回路/油门故障/制动故障/锁存/启动状态综合判定（原 drive_output_allowed，由 CalMotTrq 的扭矩仲裁调用）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

byte drive_output_allowed(void)
{
  /* The physical safety loop is never bypassed, including bench mode. */
  if(Sdc_IsClosed()==0)
    return 0;
  #if SAFETY_REQUIRE_BMS_FOR_DRIVE
  if(bms_data_age>=BMS_TIMEOUT_TICKS || bms_status_age>=BMS_TIMEOUT_TICKS)
    return 0;
#endif
#if SAFETY_BLOCK_BMS_NON_DRIVE
  /* 不再用BMS状态值作为动力输出门槛；保留BMS充电请求保护。 */
  if(bms_charging_request!=0)
    return 0;
#endif
#if SAFETY_REQUIRE_IMU_FOR_DRIVE
  if(imu_sensor_fault!=0)
    return 0;
#endif
#if MOTOR_BENCH_TEST_MODE
  /* 台架模式只绕过启动按钮；油门故障、制动故障和锁存仍切断PWM。 */
  if(ym_bz!=0 || brake_sensor_fault!=0 || brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL)
    return 0;
#else
  /* 制动油门锁存只切断PWM，不清除start_bz，也不断开整车使能。 */
  if(ym_bz!=0 || brake_sensor_fault!=0 || brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL)
    return 0;
  if(start_bz!=0x3A || scs_bz!=0)
    return 0;
#endif
  return 1;
}
