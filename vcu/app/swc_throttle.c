/* swc_throttle.c —— 双路 CAN 油门校验与容错：量程/一致性/超时/故障升级/恢复确认，输出 X、ym_bz、ym_xz
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：应用层 SWC
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/* ============================ 双路油门校验与容错 ============================ */
void validate_throttle(void)
{
  word right_raw;
  word left_raw;
  byte right_age;
  byte left_age;
  byte data_valid;
  byte fault_reason;

  /* 在读取CAN中断共享数据时短暂关中断，避免读到更新了一半的32位数据。 */
  DisableInterrupts;
  right_raw=(word)ar_data;
  left_raw=(word)al_data;
  right_age=ar_can_age;
  left_age=al_can_age;
  EnableInterrupts;
  dbg_right_raw=right_raw;          /* 保存本次两路原始值，方便不打断程序直接观察。 */
  dbg_left_raw=left_raw;


  /* 编码器调零时可能短暂跳到0x03F0~0x03FF，这一段按0处理。 */
  if(right_raw>=0x03F0 && right_raw<=0x03FF)
    right_raw=0;
  if(left_raw>=0x03F0 && left_raw<=0x03FF)
    left_raw=0;

  /* 30度量程预留2度作为油门起始死区。 */
  ar_ks=(ar_min+(ar_max-ar_min)*2/30);
  al_ks=(al_min+(al_max-al_min)*2/30);

  data_valid=0;
  fault_reason=0;

  /* 任一路油门CAN超过约100ms未更新，立即判为无效，禁止继续使用最后一次油门值。 */
#if !MOTOR_BENCH_TEST_MODE
  if(right_age>=THROTTLE_CAN_TIMEOUT_TICKS || left_age>=THROTTLE_CAN_TIMEOUT_TICKS)
    fault_reason=1;
  else
#endif
  if(right_raw<=ar_max+5 && left_raw<=al_max+5)
  {
    if(abs_sint((signed int)right_raw-(signed int)left_raw)<=10)
    {
      /* 小于起始死区的值按起始值处理，防止零点漂移产生微小油门。 */
      if(right_raw<=ar_ks) right_raw=ar_ks;
      if(left_raw<=al_ks) left_raw=al_ks;

      /* 保留5个原始计数的宽限，宽限范围内按0x41满油门处理。 */
      if(right_raw>ar_max) right_raw=ar_max;
      if(left_raw>al_max) left_raw=al_max;

      /* 两路有效时采用右路作为本次油门值，左右差值只用于一致性判断。 */
      ym_xz=right_raw;
      data_valid=1;
    }
    else
      fault_reason=3;       /* 两路数据差值过大 */
  }
  else
    fault_reason=2;         /* 任一路超出允许范围 */

  dbg_throttle_reason=fault_reason; /* 记录本周期为什么允许或禁止油门输出。 */

  if(data_valid!=0)
  {
    /* 只有连续两个20ms周期有效，才允许清除故障并恢复动力，避免接触不良时反复放行。 */
    if(ds_bz!=0 && ym_recovery_ticks<THROTTLE_RECOVERY_CONFIRM_TICKS)
      ym_recovery_ticks++;

    if(ym_recovery_ticks>=THROTTLE_RECOVERY_CONFIRM_TICKS)
    {
      ym_bz=0;
      throttle_data_ready=1;
      if(ym_xz<=ar_ks)
        X=0;
      else
        X=(ym_xz-ar_ks)*100/(ar_max-ar_ks);
      if(X>100) X=100;
      ym_js=0;
    }
    else
    {
      throttle_data_ready=0;
      /* 恢复确认尚未完成，仍保持PWM关闭。 */
      ym_bz=0x01;
      X=0;
    }
  }
  else
  {
    /* 故障计数严格按20ms请求增加，不再受主循环运行速度影响。 */
    if(ds_bz!=0 && ym_js<4)
      ym_js++;
    ym_recovery_ticks=0;
    throttle_data_ready=0;

    /* 失效时把当前油门置零，PWM安全门控会立即禁止输出，不继续使用旧油门。 */
    X=0;
    if(fault_reason==1 && ym_gz1<255) ym_gz1++;
    if(fault_reason==2 && ym_gz2<255) ym_gz2++;
    if(fault_reason==3 && ym_gz3<255) ym_gz3++;

    /* 连续4个20ms周期异常升级为持续故障；1~3个周期也不允许继续输出PWM。 */
    if(ym_js>=4)
      ym_bz=0x7F;
    else
      ym_bz=0x01;
  }
}
