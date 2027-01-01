/* swc_display.c —— 100ms 仪表：故障码选择 + 0x03 显示帧组包（16 字节带 XOR 校验）经 SCI2 发送
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：应用层 SWC
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/* ============================ 100ms仪表数据发送 ============================ */
/* 根据ADC、制动和油门状态选择仪表故障码。 */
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

/* 组装并发送当前迪文仪表使用的0x03帧。 */
void send_display_100ms(void)
{
  byte i;

  if(fs_bz==0)
    return;

  sci_fs[0]=0x55;
  sci_fs[1]=0x03;
  sci_fs[2]=vol_jg;            /* 小电池电压，单位0.1V。 */
  sci_fs[3]=(byte)(bms_current_da>>8);
  sci_fs[4]=(byte)(bms_current_da&0x00FF);

#if LINE_COMM_TEST
  /* 通讯测试时覆盖行程值；正常使用时LINE_COMM_TEST必须为0。 */
  {
    static word test_line_mm=0;
    static byte test_line_dir=0;

    if(test_line_dir==0)
    {
      if(test_line_mm<line_max_mm)
        test_line_mm+=10;
      else
        test_line_dir=1;
    }
    else
    {
      if(test_line_mm>0)
        test_line_mm-=10;
      else
        test_line_dir=0;
    }
    line_disp_mm=test_line_mm;
  }
#endif

  sci_fs[5]=(byte)(line_disp_mm>>8);
  sci_fs[6]=(byte)(line_disp_mm&0x00FF);
  sci_fs[7]=(byte)(bms_soc_tenth>>8);
  sci_fs[8]=(byte)(bms_soc_tenth&0x00FF);
  fill_display_fault_code();

  /* byte13~14新增动力电池总电压，单位0.1V；原有字段位置保持不变。 */
  sci_fs[13]=(byte)(bms_voltage_dv>>8);
  sci_fs[14]=(byte)(bms_voltage_dv&0x00FF);

  sci_fs[15]=0;
  for(i=0;i<15;i++)
    sci_fs[15]^=sci_fs[i];

  for(i=0;i<16;i++)
    send_sj(sci_fs[i]);

  DisableInterrupts;
  if(fs_bz>0)
    fs_bz--;
  EnableInterrupts;
}
