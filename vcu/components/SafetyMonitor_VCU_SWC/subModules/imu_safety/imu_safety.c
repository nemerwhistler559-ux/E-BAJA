/* imu_safety.c —— [SafetyMonitor] 九轴姿态安全监控：仅在启用前后驱分配(IMU_SPLIT_ENABLE=1)时生效，
 * 未收到过有效角度帧或超过约300ms未更新则置 imu_sensor_fault；未启用分配时恒为 0。
 * 原函数 update_imu_safety（legacy 1036-1047 行）。
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void ImuSafety_Run(void)
{
#if IMU_SPLIT_ENABLE
  if(imu_angle_valid==0 || imu_age_ticks>IMU_TIMEOUT_TICKS)
    imu_sensor_fault=1;
  else
    imu_sensor_fault=0;
#else
  /* 九轴不参与扭矩分配：不把姿态数据缺失当作故障。 */
  imu_sensor_fault=0;
#endif
}
