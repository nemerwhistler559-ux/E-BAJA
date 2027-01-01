/* SWC_CalMotTrq.c —— CalMotTrq_VCU_SWC 骨架(runnable)：制动优先判定 + 20ms 扭矩仲裁（对标公司 CalMotTrqHWA 的 Arbitrate runnable：
 * 一个 runnable 内顺序裸调子模块 BrakePriority→Derate→Ramp→TorqueVector，无 SWC 内异步）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void CalMotTrq_Run(void)
{
  /* 每轮执行：制动优先 500ms 锁存 / 完全制动锁止 / 46 脚 BRK_sgn 输出（原 update_brake_latch） */
  BrakePriority_Run();

  /* ↓ 20ms 控制节拍（ds_bz>0）才执行：输出仲裁 → 制动降额 → 油门缓升 → 前后分配 → PWM */
  if(ds_bz==0)
    return;

#if PWM_FIXED_HALF_TEST_ONLY
  /* 固定半油门测试绕开油门输入，仅用于检查PWM和后级电压。 */
  ym_dq=50;
  front_cmd=50;
  rear_cmd=50;
  pwm1_set_split_percent(front_cmd,rear_cmd);
#else
  if(drive_output_allowed()!=0)
  {
    ym_mb=Derate_Step(X);
    ym_dq=Ramp_Step(ym_dq,ym_mb);
    TorqueVector_Step(ym_dq,&front_cmd,&rear_cmd);
    pwm1_set_split_percent(front_cmd,rear_cmd);
  }
  else
  {
    /* 任一安全条件失效都立即撤销PWM，不经过缓降。 */
    ym_dq=0;
    pwm1_set_split_percent(0,0);
  }
#endif

  /* 每次只消费一个20ms请求，剩余请求留到下一轮主循环。 */
  DisableInterrupts;
  if(ds_bz>0)
    ds_bz--;
  EnableInterrupts;
}
