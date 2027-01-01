/* derate.c —— [CalMotTrq] 制动降额子模块：按制动百分比降油门，制动与油门同超 50% 优先制动（原 apply_brake_derate）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

word Derate_Step(word requested_throttle)
{
  if(brake_stage==BRAKE_STAGE_NONE)
    return requested_throttle;

  if(brake_percent>=BRAKE_OVERLAP_PERCENT && requested_throttle>=BRAKE_OVERLAP_PERCENT)
    return 0;

  return (word)((ulong)requested_throttle*(100-brake_percent)/100);
}
