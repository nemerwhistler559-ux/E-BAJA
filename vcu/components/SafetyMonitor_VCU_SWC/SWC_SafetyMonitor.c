/* SWC_SafetyMonitor.c —— SafetyMonitor_VCU_SWC 骨架(runnable)：imu_safety → vehicle_fsm（顺序调用，无算法）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void SafetyMonitor_Run(void)
{
  ImuSafety_Run();
  VehicleFsm_Run();
}
