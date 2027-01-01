/* ramp.c —— [CalMotTrq] 油门缓升子模块：增按固定步长、降立即跟随（原 ramp_throttle_toward）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

word Ramp_Step(word current_throttle, word target_throttle)
{
  if(target_throttle<=current_throttle)
    return target_throttle;

  if((target_throttle-current_throttle)>THROTTLE_RAMP_UP_STEP_PERCENT)
    return current_throttle+THROTTLE_RAMP_UP_STEP_PERCENT;

  return target_throttle;
}
