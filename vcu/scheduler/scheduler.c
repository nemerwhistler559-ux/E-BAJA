/* scheduler.c —— 调度层（替代 RTE）：超级循环按固定顺序调用 4 个 SWC 的 runnable。
 * 对应原 App_Schedule_Run 的 7 步（行为等价；仅重排两处无数据依赖的调用：driveline 提前到 SigPro、imu_safety 挪到 Safety）：
 *   SigPro_Run        : sensing → brake_pressure → [ds_bz] pedalbox → [ds_bz] driveline
 *   SafetyMonitor_Run : imu_safety → vehicle_fsm
 *   CalMotTrq_Run     : brake_priority → [ds_bz] 输出仲裁 → derate → ramp → torque_vector → PWM；消费 ds_bz
 *   Telem_Run         : [fs_bz] fault_code → dash_frame → SCI2；消费 fs_bz
 * 节拍来源：driver/drv_rtc.c 的 RTC 10ms 中断（置 ds_bz/fs_bz 请求标志）。
 */
#include <hidef.h>
#include "derivative.h"
#include "../vcu_api.h"

/* App_Init —— SWC/调度初始化钩子（当前各 SWC 依赖上电默认值与全局初值，无额外初始化） */
void App_Init(void)
{
}

void App_Run(void)
{
    __RESET_WATCHDOG();

    SigPro_Run();
    SafetyMonitor_Run();
    CalMotTrq_Run();
    Telem_Run();
}
