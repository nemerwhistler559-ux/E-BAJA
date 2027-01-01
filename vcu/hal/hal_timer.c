/* hal_timer.c —— RTC 10ms 节拍初始化 + delay/delay1 忙等延时
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void Hal_Rtc_Init(void)
{
	//RTC初始化//
	RTCMOD = 0x00;                 //           
	RTCSC = 0b00011011;            // 定时10ms
}

void delay (byte len)
{ 
	byte j;
	  word i;
	    
	  for(j=0;j<len;j++)    
	    for(i=0;i<39978;i++){__RESET_WATCHDOG(); }	
}     

void delay1 (byte len)
{ 
	byte j;
	  word i;
	    
	  for(j=0;j<len;j++)    
	    for(i=0;i<3200;i++){__RESET_WATCHDOG(); }	
}
