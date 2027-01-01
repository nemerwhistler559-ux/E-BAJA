/* hal_system.c —— 系统初始化：看门狗选项/时钟等待/端口配置/内部时钟微调/SCI1+SCI2 9600bps/RTC/上电延时（原 main 234-311 行）
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

void Hal_SystemInit(void)
{
  DisableInterrupts;

  /*
   * 看门狗/系统选项配置。
   * SOPT1/SOPT2 与原程序保持一致，不在这里展开修改。
   */
  SOPT1 = 0b11011000;
  SOPT2 = 0b00000000;

  /* 等待内部时钟 FLL 锁定，锁定前持续喂狗，防止复位 */
  while(!MCGSC_LOCK){__RESET_WATCHDOG();}

  /*
   * 端口初始化。
   * 当前小芯片主要使用：
   *   PTE0/TXD1 -> 迪文屏 DIN
   *   PTE1/RXD1 -> 迪文屏 DOUT（当前基本不用）
   *   PTE6/TXD2 -> 主控/485方向发送（当前主要接收主控）
   *   PTE7/RXD2 -> 接收主控数据
   *   PTE5      -> 485方向控制脚，保留旧程序用法
   */
  PTADD = 0b11111111;
  PTAD = 0x00;

  PTBDD = 0b11111111;
  PTBD = 0x00;

  PTDDD = 0b11111111;
  PTDD = 0x00;

  PTEDD = 0b01111101;
  PTEPE = 0b10000010;
  PTED = 0x00;

  PTGDD = 0b01111101;
  PTGPE = 0b00000010;
  PTGD = 0x00;

  /* 内部时钟微调，沿用原程序参数 */
  MCGTRM = 0xA8;
  MCGSC &= 0xFE;
  delay(1);

  /*
   * SCI1：小芯片 -> 迪文液晶屏
   * 波特率 9600bps：8MHz / (16 * 52)，52 = 0x34。
   */
  SCI1BDH = 0;
  SCI1BDL = 0x34;
  SCI1C1 = 0;
  SCI1C2_TE = 1;
  SCI1C2_RE = 1;

  /*
   * SCI2：64脚主控 -> 小芯片
   * 波特率同样 9600bps。
   * RIE=1 打开接收中断，收到每个字节都会进入 Sci2rx()。
   */
  SCI2BDH = 0;
  SCI2BDL = 0x34;
  SCI2C1 = 0;
  SCI2C2_TE = 1;
  SCI2C2_RE = 1;
  SCI2C2_RIE = 1;

  /* RTC 只维护自己的节拍；当前刷新由 Sci2rx() 收到有效新帧后置 xs_bz，避免无数据时反复重画。 */
  RTCMOD = 0x00;
  RTCSC = 0b00011101;

  /*
   * 等待迪文屏上电初始化完成。
   *
   * 脱离调试盒独立上电时，小芯片启动可能比屏幕快很多；
   * 如果这里等待不够，前面的中文标签命令会被屏忽略。
   * 所以这里适当加长等待时间；后面收到主控数据后还会补画整屏。
   */
  delay(40);
  EnableInterrupts;
}
