/* drv_rtc.c —— RTC 10ms 中断：分频产生 20ms/100ms 调度请求(ds_bz/fs_bz) + 超时计时 + 待驶灯/蜂鸣器倒计时
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

//RTC中断
void interrupt Rtc()
{  
   /* 三个计数器把基础 RTC 节拍分成控制、油门巡检和仪表发送周期。 */
   static byte rtc_fp=0;       //累计2次约20ms，给ds_bz增加一个待处理请求
   static byte sci_fp=0;       //仪表帧发送周期计数
  //word  z;
   rtc_fp++;
   /* RTC基础周期约10ms；累计2次后增加一个20ms请求，最多暂存CONTROL_PENDING_MAX个。 */
   if(rtc_fp==2)       //CAN20ms定时
   {
	 rtc_fp=0;
     if(ds_bz<CONTROL_PENDING_MAX)
       ds_bz++;
   }

   /* 待驶状态指示：35脚亮约1秒；正式启动后由状态机保持常亮。 */
   if(start_bz==0x2A && ready_led_pulse_ticks!=0)
   {
     PTDD_PTDD4=1;
     ready_led_pulse_ticks--;
     if(ready_led_pulse_ticks==0)
       PTDD_PTDD4=0;
   }
   else if(start_bz!=0x3A)
   {
      ready_led_pulse_ticks=0;
      PTDD_PTDD4=0;
   }

   if(buzzer_ticks!=0)
   {
     buzzer_ticks--;
     if(buzzer_ticks==0)
       PTBD = PTBD & (byte)(~BEEP_PIN_MASK);
   }

   sci_fp++;
   /* DISPLAY_PERIOD_TICKS=10，约100ms增加一个仪表发送请求，最多暂存DISPLAY_PENDING_MAX个。 */
   if(sci_fp==DISPLAY_PERIOD_TICKS)
   {
    sci_fp=0;
    if(fs_bz<DISPLAY_PENDING_MAX)
      fs_bz++;
   }
   /* BMS通信超时计数只在中断中递增；收到新的0x1E1帧时由Canrx()清零。 */
   if(bms_data_age<BMS_TIMEOUT_TICKS)
     bms_data_age++;
   if(bms_status_age<BMS_TIMEOUT_TICKS)
     bms_status_age++;
   /* 左右油门分别计时；任一路收到有效帧时只清零自己的计数。 */
   if(ar_can_age<THROTTLE_CAN_TIMEOUT_TICKS) ar_can_age++;
   if(al_can_age<THROTTLE_CAN_TIMEOUT_TICKS) al_can_age++;
   /* 九轴角度帧也做独立超时计数；IMU_SPLIT_ENABLE=1时由控制函数判断是否还能使用姿态。 */
   if(imu_age_ticks<255) imu_age_ticks++;
   RTCSC|= 0x80;//清除发送标志/	
}
