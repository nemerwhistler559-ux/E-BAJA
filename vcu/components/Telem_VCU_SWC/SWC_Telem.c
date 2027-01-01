/* SWC_Telem.c —— Telem_VCU_SWC 骨架(runnable)：100ms（fs_bz）门控的仪表发送 —— 组包 DashFrame_Build → SCI2 发送 → 消费请求
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void Telem_Run(void)
{
  byte i;

  if(fs_bz==0)
    return;

  /* 组包（内部调 fault_code）+ 逐字节发送 + 消费一个 100ms 请求 */
  DashFrame_Build();
  for(i=0;i<16;i++)
    send_sj(sci_fs[i]);

  DisableInterrupts;
  if(fs_bz>0)
    fs_bz--;
  EnableInterrupts;
}
