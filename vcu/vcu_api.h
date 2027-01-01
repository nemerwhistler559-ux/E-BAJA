/* vcu_api.h —— 汇总头：所有模块声明（各 .c 统一 include） */
#ifndef VCU_API_H
#define VCU_API_H

#include "vcu_config.h"
#include "vcu_globals.h"

/* HAL 硬件抽象层 */
#include "hal/hal_system.h"
#include "hal/hal_timer.h"
#include "hal/hal_adc.h"
#include "hal/hal_sci.h"
#include "hal/hal_pwm.h"
#include "hal/hal_can.h"
#include "hal/hal_gpio.h"

/* 驱动层 */
#include "driver/drv_adc.h"
#include "driver/drv_pwm.h"
#include "driver/drv_rtc.h"
#include "driver/drv_uart_imu.h"
#include "driver/drv_can.h"

/* common_libs 公共库 */
#include "common_libs/lerp_lut/lerp_lut.h"
#include "common_libs/dearunits/dearunits.h"
#include "common_libs/filter/filter.h"
#include "common_libs/utils/utils.h"

/* components —— SWC 与子模块 */
#include "components/SigPro_VCU_SWC/SWC_SigPro.h"
#include "components/SigPro_VCU_SWC/subModules/sensing/sensing.h"
#include "components/SigPro_VCU_SWC/subModules/brake_pressure/brake_pressure.h"
#include "components/SigPro_VCU_SWC/subModules/pedalbox/pedalbox.h"
#include "components/SigPro_VCU_SWC/subModules/driveline/driveline.h"
#include "components/CalMotTrq_VCU_SWC/SWC_CalMotTrq.h"
#include "components/CalMotTrq_VCU_SWC/subModules/brake_priority/brake_priority.h"
#include "components/CalMotTrq_VCU_SWC/subModules/derate/derate.h"
#include "components/CalMotTrq_VCU_SWC/subModules/ramp/ramp.h"
#include "components/CalMotTrq_VCU_SWC/subModules/torque_vector/torque_vector.h"
#include "components/SafetyMonitor_VCU_SWC/SWC_SafetyMonitor.h"
#include "components/SafetyMonitor_VCU_SWC/subModules/imu_safety/imu_safety.h"
#include "components/SafetyMonitor_VCU_SWC/subModules/vehicle_fsm/vehicle_fsm.h"
#include "components/SafetyMonitor_VCU_SWC/subModules/sdc_monitor/sdc_monitor.h"
#include "components/SafetyMonitor_VCU_SWC/subModules/drive_enable/drive_enable.h"
#include "components/Telem_VCU_SWC/SWC_Telem.h"
#include "components/Telem_VCU_SWC/subModules/fault_code/fault_code.h"
#include "components/Telem_VCU_SWC/subModules/dash_frame/dash_frame.h"

/* 调度 */
#include "scheduler/scheduler.h"

#endif /* VCU_API_H */
