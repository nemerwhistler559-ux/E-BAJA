/* swc_brake.c —— 油压制动档位状态机（无/轻微/部分/完全 + 迟滞）与传感器故障确认
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：应用层 SWC
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/* ============================ 油压制动档位判断 ============================ */
/*
 * 根据滤波后的br_jg判断当前制动档位。
 * 每个档位都有独立的进入阈值和退出阈值：进入阈值较高，退出阈值较低。
 * 这样压力在临界值附近小幅波动时，档位不会在两个状态之间快速跳变。
 *
 * 当前策略按制动程度分层处理：轻微/部分制动按制动百分比降低目标油门；
 * 制动和油门都达到50%时，软件把目标油门暂时置零；油压达到2.20V完全制动时，
 * 通过46脚触发外部Q26，把远驱BRK_sgn拉到GND。
 */
void update_brake_pressure_state(void)
{
  /*
   * 传感器正常输出约从0.48V开始，机械极限可能达到2.80V；低于0.34V或高于3.03V，说明可能短地、断线、
   * 过压或ADC通道异常。故障需要连续3个20ms周期确认，避免一个采样毛刺就误锁止。
   */
  if(ds_bz!=0)
  {
    if(adc_sample_fault!=0 || br_jg<BRAKE_SENSOR_MIN_VALID_ADC || br_jg>BRAKE_SENSOR_MAX_VALID_ADC)
    {
      if(brake_sensor_fault_ticks<BRAKE_SENSOR_FAULT_CONFIRM_TICKS)
        brake_sensor_fault_ticks++;
      if(brake_sensor_fault_ticks>=BRAKE_SENSOR_FAULT_CONFIRM_TICKS)
        brake_sensor_fault=1;
    }
    else
    {
      /* 恢复正常也要连续确认，防止传感器在临界处反复解除/进入故障。 */
      if(brake_sensor_fault_ticks>0)
        brake_sensor_fault_ticks--;
      if(brake_sensor_fault_ticks==0)
        brake_sensor_fault=0;
    }
  }

  /* 油压信号异常按失效安全处理：进入完全制动档，后续锁存函数会保持低刹。 */
  if(brake_sensor_fault!=0)
  {
    brake_percent=100;
    brake_stage=BRAKE_STAGE_FULL;
    /* PTD5/36由倒档三路输出逻辑统一控制。 */
    br_bz=0xAF;
    return;
  }

  /* 把0.48~2.20V线性换算为0~100%的制动程度；2.20V以上直接饱和为100%。 */
  if(br_jg<=BRAKE_PRESSURE_ZERO_ADC)
    brake_percent=0;
  else if(br_jg>=BRAKE_PRESSURE_ZERO_ADC+BRAKE_PRESSURE_SPAN_ADC)
    brake_percent=100;
  else
    brake_percent=(word)((ulong)(br_jg-BRAKE_PRESSURE_ZERO_ADC)*100/BRAKE_PRESSURE_SPAN_ADC);

  /* 无制动状态：只有压力达到轻微制动进入阈值时才进入制动状态。 */
  if(brake_stage==BRAKE_STAGE_NONE)
  {
    if(br_jg>=BRAKE_FULL_ON_ADC)
      brake_stage=BRAKE_STAGE_FULL;
    else if(br_jg>=BRAKE_PARTIAL_ON_ADC)
      brake_stage=BRAKE_STAGE_PARTIAL;
    else if(br_jg>=BRAKE_LIGHT_ON_ADC)
      brake_stage=BRAKE_STAGE_LIGHT;
  }
  /* 轻微制动状态：压力升高可以进入更高档，只有降到轻微解除值以下才退出。 */
  else if(brake_stage==BRAKE_STAGE_LIGHT)
  {
    if(br_jg>=BRAKE_FULL_ON_ADC)
      brake_stage=BRAKE_STAGE_FULL;
    else if(br_jg>=BRAKE_PARTIAL_ON_ADC)
      brake_stage=BRAKE_STAGE_PARTIAL;
    else if(br_jg<=BRAKE_LIGHT_OFF_ADC)
      brake_stage=BRAKE_STAGE_NONE;
  }
  /* 部分制动状态：压力升高进入急刹；压力下降先回到轻微档，再继续解除。 */
  else if(brake_stage==BRAKE_STAGE_PARTIAL)
  {
    if(br_jg>=BRAKE_FULL_ON_ADC)
      brake_stage=BRAKE_STAGE_FULL;
    else if(br_jg<=BRAKE_PARTIAL_OFF_ADC)
    {
      if(br_jg>=BRAKE_LIGHT_ON_ADC)
        brake_stage=BRAKE_STAGE_LIGHT;
      else
        brake_stage=BRAKE_STAGE_NONE;
    }
  }
  /* 完全制动状态：只有压力降到完全制动解除阈值以下，才允许退出完全制动档。 */
  else
  {
    if(br_jg<=BRAKE_FULL_OFF_ADC)
    {
      if(br_jg>=BRAKE_PARTIAL_ON_ADC)
        brake_stage=BRAKE_STAGE_PARTIAL;
      else if(br_jg>=BRAKE_LIGHT_ON_ADC)
        brake_stage=BRAKE_STAGE_LIGHT;
      else
        brake_stage=BRAKE_STAGE_NONE;
    }
  }

  /* 任意制动档位都点亮制动指示灯，并让原有PWM门控知道当前正在制动。 */
  if(brake_stage!=BRAKE_STAGE_NONE)
  {
    /* PTD5/36由倒档三路输出逻辑统一控制。 */
    br_bz=0xAF;
  }
  else
  {
    /* PTD5/36由倒档三路输出逻辑统一控制。 */
    br_bz=0;
  }
}
