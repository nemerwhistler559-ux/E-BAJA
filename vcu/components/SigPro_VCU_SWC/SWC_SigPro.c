/* SWC_SigPro.c —— SigPro_VCU_SWC 骨架(runnable)：只做顺序调用，不含算法。
 * 顺序：sensing(采集换算) → brake_pressure(油压档位) → [ds_bz] pedalbox(双路油门校验) → [ds_bz] driveline(倒档消抖)
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void SigPro_Run(void)
{
  Sensing_Run();
  BrakePressure_Run();
  if(ds_bz!=0)
  {
    Pedalbox_Run();
    Driveline_Run();
  }
}
