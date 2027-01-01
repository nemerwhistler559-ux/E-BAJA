/* fault_code.c —— [Telem] 仪表故障码选择：BMS 通信中断/报警码/本机刹车-ADC 故障/IMU 故障/双路油门故障 → sci_fs[9..12]（原 fill_display_fault_code）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void fill_display_fault_code(void)
{
  /* BMS通信超时优先显示，避免继续使用已经过期的电池数据。 */
  if(bms_data_age>=BMS_TIMEOUT_TICKS || bms_status_age>=BMS_TIMEOUT_TICKS)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x03;              /* 0xF103：BMS通信中断 */
  }
  else if(bms_alarm_code!=0x00FF && bms_alarm_code!=0xFFFF)
  {
    sci_fs[9]=(byte)(bms_alarm_code>>8);
    sci_fs[10]=(byte)(bms_alarm_code&0x00FF);
  }
  else if(brake_sensor_fault!=0 || adc_sample_fault!=0)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x01;              /* 0xF101：本机刹车/ADC故障 */
  }
  else if(imu_sensor_fault!=0)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x04;
  }
  else if(ym_bz!=0)
  {
    sci_fs[9]=0xF1;
    sci_fs[10]=0x02;              /* 0xF102：双路油门故障 */
  }
  else
  {
    sci_fs[9]=0x00;
    sci_fs[10]=0xFF;              /* 0x00FF：无故障 */
  }

  /* byte11：BMS运行状态；byte12：通信状态，1表示最近收到有效BMS帧。 */
  sci_fs[11]=bms_status;
  sci_fs[12]=(bms_data_age<BMS_TIMEOUT_TICKS && bms_status_age<BMS_TIMEOUT_TICKS)?1:0;
}
