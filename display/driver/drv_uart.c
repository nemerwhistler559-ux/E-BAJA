/* drv_uart.c —— RTC 节拍中断 + SCI2 接收中断（主控 0x03 帧解析到显示变量；【Phase-2 待办】解析下沉中间件 mid_proto）
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

void interrupt Rtc()
{
  static byte rtc_fp = 0;
  rtc_fp++;
  if(rtc_fp == 3)
  {
    rtc_fp = 0;
    /* 不再周期性强制刷新，避免数值区域闪烁。
       收到主控新数据时，Sci2rx() 会置 xs_bz=1。 */
  }
  RTCSC |= 0x80;
}

void interrupt Sci2rx()
{
  /* cont_js：当前已接收的字节数；错误字节会清零并重新寻找 0x55。 */
  static byte cont_js=0;
  static byte js_bz=0;       /* 0xAA=帧格式仍有效，0=帧头或类型错误，停止接收本帧 */
  /* jy_jg：收满14字节后计算出的异或校验结果。 */
  static byte jy_jg=0;
  /* 只在上电收到第一帧后请求一次整屏补画，处理液晶上电较慢的情况。 */
  static byte startup_redraw_count=0;
  byte b;
  byte i;

  /* SCI2 接收主控的固定 14 字节显示帧：55 03 + 11 字节数据 + 异或校验。 */
  b=SCI2S1;
  sci_js[cont_js]=SCI2D;

  if(cont_js==0)
  {
    /* 0x55 是主控显示帧帧头；帧头正确才允许接收后续字节。 */
    if(sci_js[0]==0x55) js_bz=0xAA;
    else js_bz=0;
  }
  else if(cont_js==1)
  {
    /* 主控已经删除旧车速帧；小芯片只接收并显示 0x03 帧。 */
    /* 0x03 是当前仪表数据显示类型，其他类型不更新显示变量。 */
    if(sci_js[1]==0x03) js_bz=0xAA;
    else js_bz=0;
  }
  else js_bz=0xAA;  /* 帧头和类型已经确认，中间数据字节继续接收 */

  /* js_bz=0xAA 才推进接收计数，避免错位字节覆盖上一帧有效数据。 */
  if(js_bz==0xAA)
  {
    cont_js++;
    if(cont_js==14)
    {
      cont_js=0;
      jy_jg=0;
      for(i=0;i<13;i++) jy_jg^=sci_js[i];

      /* 异或校验正确才更新显示变量；校验失败时保留上一帧，避免半帧乱码。 */
      if(jy_jg==sci_js[13])
      {
        small_bat_tenth=sci_js[3];
        battery_high_temp=sci_js[4];
        total_current_da=((word)sci_js[5]<<8)|sci_js[6];
        line_disp_mm=((word)sci_js[7]<<8)|sci_js[8];
        /* byte9/byte10原为控制器和电机温度，当前协议保留位置但仪表不再使用。 */
        fault_word=((word)sci_js[11]<<8)|sci_js[12];

        /* 每收到新数据只通知数值刷新；标签不再随 100ms 数据帧反复补画。 */
        xs_bz=1;

        /* 第一帧后补画一次，处理液晶上电慢于小芯片的情况。 */
        if(startup_redraw_count<1)
        {
          startup_redraw_count++;
          if(lcd_full_redraw_pending<1) lcd_full_redraw_pending=1;
        }
      }
    }
  }
  else
  {
    /* 无效字节后重新寻找帧头。 */
    cont_js=0;
  }
}
