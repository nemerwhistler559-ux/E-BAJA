/* hal_sci.c —— SCI1（→迪文屏）/ SCI2（→主控链路）单字节与缓冲区发送
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

void send1_sj(byte fs_sj)
{
  while(!SCI1S1_TDRE){__RESET_WATCHDOG();}
  SCI1D = fs_sj;
  while(!SCI1S1_TC){__RESET_WATCHDOG();}
}

void send2_sj(byte fs_sj)
{
  while(!SCI2S1_TDRE){__RESET_WATCHDOG();}
  SCI2D = fs_sj;
  while(!SCI2S1_TC){__RESET_WATCHDOG();}
}

void send1(byte xs_lenght)
{
  byte i;
  for(i=0;i<xs_lenght;i++) send1_sj(sci_fs1[i]);
}

void send2(byte sj_lenght)
{
  byte i;
  PTED_PTED5 = 1;
  delay1(2);
  for(i=0;i<sj_lenght;i++) send2_sj(sci_fs[i]);
  delay1(2);
  PTED_PTED5 = 0;
}
