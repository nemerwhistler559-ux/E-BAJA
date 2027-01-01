/* hal_can.c —— MSCAN 250kbps 初始化与接收滤波器配置（BMS 0x1E0~0x1E3、两路油门编码器）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

   	void CAN_init(void)               //---CAN初始化函数---
   	{
   		CANCTL0_INITRQ = 1;           //请求进入初始化模式
   		while(!CANCTL1_INITAK){__RESET_WATCHDOG();}   //等待应答信号---初始化模式确认,为1时退出循环
   		 
   		CANCTL1 = 0b11000001;         // 7(CANE)-- 使能CAN模块; 6(CLKSRC)-- MSCAN为总线时钟
   		
   		CANBTR0 = 0b11000001;         //0xC1 总线时序寄存器0; 7-6(SJW=3), 5-0(BRP=1)
   		CANBTR1 = 0b00111010;         //0x3A 总线时序寄存器1; 7(SAMP=0), 6-4(TSEG2=3), 3-0(TSEG1=10)
		/* 滤波器0当前停用，配置为精确匹配的保留ID 0x7FF。 */
		CANIDAC=0b00010000;
		CANIDAR0=0xFF; CANIDAR1=0xE0; CANIDMR0=0x00; CANIDMR1=0x00;
		/* 滤波器1接收BMS标准帧0x1E0~0x1E3，中断中再按完整ID区分0x1E1和0x1E2。 */
		CANIDAR2=0x3C; CANIDAR3=0x20; CANIDMR2=0x00; CANIDMR3=0x60;
		CANIDAR4=0x00; CANIDAR5=0x20; CANIDMR4=0x00; CANIDMR5=0x00;
		CANIDAR6=0x00; CANIDAR7=0x40; CANIDMR6=0x00; CANIDMR7=0x00;				
   		
   		CANCTL0_INITRQ = 0;           //退出初始化请求
   		while(CANCTL1_INITAK);        //等待退出确认,为0时退出循环。只在本句循环时，必须要加分号, 表示为空语句循环
   		
   		CANRIER_RXFIE = 1;            //允许MSCAN接收中断--置1
   		//CANCTL0_TIME = 1;             //使能内部计时器 
   	}
