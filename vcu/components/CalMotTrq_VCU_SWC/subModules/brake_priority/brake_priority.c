/* brake_priority.c —— [CalMotTrq] 制动优先锁存 SWC 子模块：油门>=0x37 且制动>=阈值持续 500ms 锁止、油门<50% 才恢复，
 * 完全制动/传感器故障锁止、BRK_sgn 迟滞（原 update_brake_latch）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void BrakePriority_Run(void)
{
#if MOTOR_BENCH_TEST_MODE && !BRAKE_OUTPUT_IN_BENCH_MODE
  /* 只有明确关闭制动台架测试时，才在台架模式释放46脚。 */
  brake_lock=0;
  brake_signal_active=0;
  brake_unlock_ticks=0;
  set_brake_opto(0);
#else
  /*
   * 制动优先计时规则：
   *   1. 油门原始值达到或超过0x37；
   *   2. 制动踏板达到设定的制动优先阈值；
   *   3. 两个条件连续保持500ms（25个20ms周期）。
   * 满足后设置 brake_priority_lock，之后不因松开制动而自动解除。
   */
  if(brake_sensor_fault!=0)
  {
    /* 传感器故障按安全策略立即锁止，不等待500ms。 */
    brake_priority_ticks=0;
    brake_priority_lock=1;
  }
  else if(brake_priority_rearm!=0 &&
          ym_xz>=BRAKE_PRIORITY_THROTTLE_ON_RAW && br_jg>=BRAKE_PRIORITY_BRAKE_ON_ADC)
  {
    if(ds_bz!=0 && brake_priority_ticks<BRAKE_PRIORITY_TIME_TICKS)
      brake_priority_ticks++;

    if(brake_priority_ticks>=BRAKE_PRIORITY_TIME_TICKS)
      brake_priority_lock=1;
  }
  else
  {
    /* 油门原始值未达到0x37，或制动未达到阈值，重新开始500ms确认。 */
    brake_priority_ticks=0;

    /* 解锁后必须先低于0x37触发值，或确认制动已真正释放，才允许再次触发。 */
    if(brake_priority_lock==0 &&
       (ym_xz<BRAKE_PRIORITY_THROTTLE_ON_RAW || brake_stage==BRAKE_STAGE_NONE))
      brake_priority_rearm=1;
  }

  /* 传统完全制动仍然立即触发锁止，保证急刹不必等待500ms。 */
  if(brake_stage>=BRAKE_STAGE_FULL)
    brake_lock=1;

  /* 新规则的500ms锁止与原有完全制动锁止合并到同一动力切断出口。 */
  if(brake_priority_lock!=0)
    brake_lock=1;

  /* 油压传感器故障时同样保持锁存，不能因为传感器信号暂时恢复就立即给动力。 */
  if(brake_sensor_fault!=0)
    brake_lock=1;

  if(brake_lock!=0)
  {
    /*
     * 制动优先锁止解除条件：
     *   油门必须严格小于50%，并且制动传感器已经回到有效范围。
     * 松开制动本身不能解除锁止，避免驾驶员松刹车后仍保持较大油门而突然恢复动力。
     */
    if(brake_sensor_fault==0 && X<BRAKE_PRIORITY_THROTTLE_OFF && br_jg<=BRAKE_FULL_OFF_ADC)
    {
      /* 主循环可能在20ms内执行多次，所以只有存在待处理20ms请求时才允许计数。 */
      if(ds_bz!=0)
      {
        /* 每次只在20ms控制周期中累加，连续15次约等于300ms。 */
        if(brake_unlock_ticks<BRAKE_UNLOCK_CONFIRM_TICKS)
          brake_unlock_ticks++;

        /* 计数达到确认时间后才真正解除锁存。 */
        if(brake_unlock_ticks>=BRAKE_UNLOCK_CONFIRM_TICKS)
        {
          brake_lock=0;
          brake_priority_lock=0;
          brake_priority_ticks=0;
          brake_priority_rearm=0;
          brake_unlock_ticks=0;
        }
      }
    }
    else
    {
      /* 任一解除条件不满足，都重新开始确认计时。 */
      brake_unlock_ticks=0;
    }
  }
  else
  {
    /* 没有锁存时清零计数，防止上一次制动的计时残留。 */
    brake_unlock_ticks=0;

    /* 解除锁存后，油门低于0x37或制动释放才重新武装下一次制动优先事件。 */
    if(brake_sensor_fault==0 &&
       (ym_xz<BRAKE_PRIORITY_THROTTLE_ON_RAW || brake_stage==BRAKE_STAGE_NONE))
      brake_priority_rearm=1;

    /* 解锁后若油门又回到50%以上且制动仍有效，立即重新切断动力，避免越过恢复门槛。 */
    if(brake_priority_rearm==0 && X>=BRAKE_PRIORITY_THROTTLE_OFF &&
       br_jg>=BRAKE_PRIORITY_BRAKE_ON_ADC)
    {
      brake_priority_lock=1;
      brake_lock=1;
    }
  }

  /*
   * BRK_sgn的普通动作阈值与启动阈值相同：约0.60V进入，约0.57V退出。
   * 完全制动、制动优先锁存或传感器故障仍强制保持BRK_sgn，不能被普通迟滞解除。
   */
  if(brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL || brake_sensor_fault!=0)
    brake_signal_active=1;
  else if(brake_signal_active==0)
  {
    if(br_jg>=BRK_SIGNAL_ON_ADC)
      brake_signal_active=1;
  }
  else if(br_jg<=BRK_SIGNAL_OFF_ADC)
    brake_signal_active=0;

  set_brake_opto(brake_signal_active);
#endif
}
