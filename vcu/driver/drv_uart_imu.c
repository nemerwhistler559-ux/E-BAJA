/* drv_uart_imu.c —— SCI1 接收中断：九轴传感器 0x51/0x53 帧接收（【Phase-2 待办】帧解析下沉中间件 mid_proto）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/* --- SCI1接收中断(九轴) --- */

void interrupt Sci1rx()
{
  static byte cont_js=0;
  byte b;
  byte rx;

  /* 九轴文档定义的主动输出帧为 8 字节，不带校验和。 */
  b=SCI1S1;
  rx=SCI1D;

  if(cont_js==0)
  {
    if(rx==0x55)
    {
      sci_js[0]=rx;
      cont_js=1;
    }
    return;
  }

  if(cont_js==1)
  {
    if(rx==0x51 || rx==0x53)
    {
      sci_js[1]=rx;
      cont_js=2;
    }
    else if(rx==0x55)
    {
      sci_js[0]=rx;
      cont_js=1;
    }
    else cont_js=0;
    return;
  }

  sci_js[cont_js++]=rx;
  if(cont_js==8)
  {
    cont_js=0;
    if(sci_js[1]==0x51)
    {
      /* 加速度帧当前不参与车辆控制，接收后直接丢弃，避免保留无用变量。 */
    }
    else
    {
      imu_roll_raw=(signed int)(((word)sci_js[3]<<8)|sci_js[2]);
      imu_pitch_raw=(signed int)(((word)sci_js[5]<<8)|sci_js[4]);
      imu_roll_deg10=imu_raw_to_deg10(imu_roll_raw);
      imu_pitch_deg10=imu_raw_to_deg10(imu_pitch_raw);

      if(imu_zero_set==0)
      {
        imu_roll_zero_deg10=imu_roll_deg10;
        imu_pitch_zero_deg10=imu_pitch_deg10;
        imu_zero_set=1;
      }
      imu_angle_valid=1;
      imu_age_ticks=0;
    }
  }
}
