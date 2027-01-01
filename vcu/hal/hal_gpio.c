/* hal_gpio.c —— 引脚级写：46 脚光耦制动输出（PTA0）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：HAL 硬件抽象层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/*
 * 控制DZ60的46脚（PTA0）给光耦输入。
 * 外部电路逻辑为：PTA0=1使Q27导通，Q25给Q26栅极供电，Q26导通并把BRK_sgn拉到GND；
 * PTA0=0时Q27/Q25/Q26关闭，BRK_sgn释放。这里不直接操作远驱侧电压。
 * 远驱侧电气安全必须由光耦板的耐压、隔离和接线保证。
 */
void set_brake_opto(byte active)
{
#if BRAKE_MCU_OUTPUT_ACTIVE_HIGH
  if(active!=0)
    PTAD_PTAD0=1;
  else
    PTAD_PTAD0=0;
#else
  if(active!=0)
    PTAD_PTAD0=0;
  else
    PTAD_PTAD0=1;
#endif
}
