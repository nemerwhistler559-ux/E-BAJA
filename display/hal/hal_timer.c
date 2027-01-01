/* hal_timer.c —— delay / delay1 忙等延时（喂狗版）
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

void delay(byte len)
{
  byte i,j,k;
  for(k=0;k<len;k++)
    for(i=0;i<255;i++)
      for(j=0;j<255;j++) __RESET_WATCHDOG();
}

void delay1(byte lcon)
{
  byte i,j;
  for(i=0;i<lcon;i++)
    for(j=0;j<50;j++) __RESET_WATCHDOG();
}
