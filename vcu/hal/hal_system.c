/* hal_system.c —— 系统初始化：看门狗选项/时钟等待/各端口方向与初值（原 main 386-515 行）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void Hal_SystemInit(void)
{
	DisableInterrupts;    /* disable interrupts */
	SOPT1 = 0b11001000;   //0xC0--1.024s周期。COPT(7:6)--0:0 (COP 禁止), 1:1--1.024s周期;
	//<4>1--TxD2 在 PTE6 上 , RxD2 在 PTE7 上。<3>1--SCL 在 PTE4 上 , SDA 在 PTE5 上。
	SOPT2 = 0b00000000;   //内部 1-kHz 时钟是 COP 
	while(!MCGSC_LOCK){__RESET_WATCHDOG();}     /* 等待FLL被锁定结束，喂看门狗 */ 
	
	//A端口初始化
	PTADD=0b00001111;              //输出为1，输入为0
	/*
	PTA0 46 LED_RED 输出
	PTA1 49  空 输出
	PTA2 51  空 输出
	PTA3 53  空 输出
  PTA4 59 安全回路输入
  PTA5 62 CUR霍尔总电流，AD5
  PTA6 64 BRK制动压力，AD6
	PTA7 3 SPEED—FR 输入
	*/
	/* PTA0/46脚高电平会接通外部Q27/Q25/Q26；正常主程序上电时先保持低电平。 */
	PTAD=0b00000000;               //先清除所有端口输出锁存值
	PTAD_PTAD0=0;                  //正常模式：上电先释放BRK_sgn
	//B端口初始化
	PTBDD=0b00001111;              
	/*
	PTB0 44 BEEF 输出
	PTB1 48 DT-ALARM 输出
	PTB2 50 旧版DT-ALARM，当前保持关闭
	PTB3 53 空 输出
	PTB4 60 倒档12V处理后输入
	PTB5 63 INPUT１输入
	PTB6 1 SPEED—RL　输入
	PTB7 5 SPEED—RR　输入
	*/
	PTBD=0b00000000;               //将PTBD清零；48脚和旧50脚默认关闭，PTB4为倒档输入
	//C端口初始化
	PTCDD=0b11101111;              
	/*
	PTC0 43 LED—FAULT 输出
	PTC1 45 LED_GREEN 输出
	PTC2 47 空 输出
	PTC3 52 空 输出
	PTC4 61 START 输入
	PTC5 2 空 输出
	PTC6 4 空 输出
	PTC7 6 空 输出
	*/
	PTCD=0b00000000;               //先将PTC端口输出锁存值清零
	PTCD_PTCD1=0;                  //正常默认：45脚输出低电平
	//D端口初始化
	/*
	 * 必须先写输出锁存值，再把端口改成输出。当前5401输入级在33/34脚低电平时可能导通，
	 * 因此上电、复位以及TPM接管前先把PTD2/PTD3置高，使两路油门保持关闭。
	 */
	PTDD=0b00001100;               //先把33/34脚锁存为高电平，其余普通输出保持低电平
	PTDDD=0b10111111;              //再设置方向：PTD2/33脚、PTD3/34脚作为TPM1 PWM输出，PTD6为输入
	/*
	 PTD0 31 空 输出
	 PTD1 32 空 输出
	 PTD2 33 TPM1CH0 PWM输出，上电默认高电平关闭5401
	 PTD3 34 TPM1CH1 PWM输出，上电默认高电平关闭5401
	 PTD4 35 LED_START 输出
	 PTD5 36 LED_DT2 输出
	 PTD6 40 空 输出(相连为输入)
	 PTD7 41 空 输出
	 */
	//E端口初始化
	PTEDD=0b01111101;             
	/*
	 PTE0/TXD1 15 九轴 输出
	 PTE1/RXD1 16 九轴 输入
	 PTE2 17 空 输出
	 PTE3 18 空 输出
	 PTE4 19 空 输出
	 PTE5 20 空 输出
	 PTE6/TXCAN 29 输出 
	 PTE7/RXCAN 30 输入
	 */
	PTED=0b00000000;
	//F端口初始化
	PTFDD=0b11111101;              
	/*
	 PTF0/TXD2 23 2.4G 输出
	 PTF1/RXD2 24 2.4G 输入
	 PTF2 25 空 输出
	 PTF3 26 空 输出
	 PTF4 12 空 输出
	 PTF5 13 空 输出
	 PTF6 14 空 输出
	 PTF7 37 空 输出
	 */
	PTFD=0b00000000;
	//G端口初始化
	PTGDD=0b00110111;             
	/*
	 PTG0 9 空 输出
	 PTG1 10 空 输出
	 PTG2 21 2.4G 输出
	 PTG3 22 2.4G 输入
	 PTG4 27 空 输出
	 PTG5 28 空 输出
	 */
	PTGD=0b00000100; //无线模块set必须置1

#if GPIO_OUTPUT_TEST_ONLY
        /*
         * 纯GPIO测试在所有端口方向配置完成后立即执行。
         * 这里直接写PTA0/PTC1，不进入RTC、ADC、CAN、PWM和制动状态判断，
         * 因此45脚、46脚的电平只由上面的两个测试电平开关决定。
         */
#if GPIO_TEST_46_LEVEL
        PTAD_PTAD0=1;                  //测试46脚：输出高电平，驱动BRK_sgn后级
#else
        PTAD_PTAD0=0;                  //测试46脚：输出低电平，释放BRK_sgn后级
#endif
#if GPIO_TEST_45_LEVEL
        PTCD_PTCD1=1;                  //测试45脚：输出高电平，驱动LED_DT后级
#else
        PTCD_PTCD1=0;                  //测试45脚：输出低电平，关闭LED_DT后级
#endif
        while(1)
        {
                /* 主程序已被测试循环截停，只定期喂狗，防止看门狗复位影响测量。 */
                __RESET_WATCHDOG();
        }
#endif
	
	MCGTRM = 0xAD;            //调节时钟 TRIM  <1>-A8；<2>-A5
	MCGSC |= 0x01;          //FTRIM=1	<1><2>
	//MCGSC &= 0xFE;          //FTRIM=0
	delay(4);                //延时4/8=0.5s 
}
