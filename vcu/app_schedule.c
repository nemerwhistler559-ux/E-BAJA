/* app_schedule.c —— 调度：当前=超级循环 7 步序列（RTC 节拍 + 请求标志消费）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：调度层
 */
#include <hidef.h>
#include "derivative.h"
#include "../vcu_api.h"

/* App_Schedule_Run —— 原 main 的 for(;;) 主循环体（586-611 行）原样迁出。
 * 节拍来源：drv_rtc.c 的 RTC 中断置 ds_bz(20ms)/fs_bz(100ms) 请求标志；
 * 各 SWC 自行按标志消费（--Phase-2 计划改为表驱动调度表）。*/
void App_Schedule_Run(void)
{
    __RESET_WATCHDOG();

    /* 1. 采集四路 ADC，并完成滤波和工程量换算。 */
    sample_adc_inputs();

    /* 2. 根据油压ADC值判断当前制动档位，并给出带迟滞的制动状态。 */
    update_brake_pressure_state();
    update_imu_safety();

    /* 3. 先校验油门，使启动状态机使用本周期最新的双路油门状态。 */
    if(ds_bz!=0)
      validate_throttle();

    /* 4. 根据刹车、启动键和安全回路更新启动安全状态。 */
    update_start_safety();

    /* 5. 处理“制动与油门同时存在”的锁存逻辑，并控制46脚光耦输出。 */
    update_brake_latch();

    /* 6. 到达 20ms 请求时更新缓升目标并写入两路 PWM。 */
    process_control_20ms();

    /* 7. 到达 100ms 请求时组包并发送仪表数据。 */
    send_display_100ms();
}
