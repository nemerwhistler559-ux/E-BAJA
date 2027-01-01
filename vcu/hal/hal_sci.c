/* hal_sci.c —— SCI1（九轴）/ SCI2（仪表+无线）9600bps 初始化，send_sj 逐字节发送
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void Hal_Sci1_Init(void)
{
	SCI1BDH = 0;
	SCI1BDL = 0x34;            //设置波特率9600bps = 8M/(16*52), 0x34=52
	SCI1C1 = 0;                //正常模式
	SCI1C2 = 0b00100100;       //打开接收器——九轴传感器
}

void Hal_Sci2_Init(void)
{
	SCI2BDH = 0;
	SCI2BDL = 0x34;            //设置波特率9600bps = 8M/(16*52), 0x34=52
	SCI2C1 = 0;                //正常模式
	SCI2C2 = 0b00001000;       //打开发送器——2.4G无线模块和CK（仪表）
}

/* -----SCI发送函数------*/

void send_sj(byte fs_sj) 
{
  byte c;

  while(SCI2S1_TDRE==0){__RESET_WATCHDOG();}     /* 等待发送缓冲区空，喂看门狗 */      
  
    c = SCI2S1;           //清除发送标志: 先读后写
    SCI2D = fs_sj;        //写数据到缓冲区--发送数据
    __RESET_WATCHDOG();   //延时4*0.125us=0.5us
    __RESET_WATCHDOG();
    __RESET_WATCHDOG();
}
