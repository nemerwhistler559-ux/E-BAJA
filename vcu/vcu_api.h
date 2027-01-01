/* vcu_api.h —— 汇总头：所有模块声明（供各 .c 统一 include） */
#ifndef VCU_API_H
#define VCU_API_H

#include "vcu_config.h"
#include "vcu_globals.h"

#include "hal/hal_system.h"
#include "hal/hal_timer.h"
#include "hal/hal_adc.h"
#include "hal/hal_sci.h"
#include "hal/hal_pwm.h"
#include "hal/hal_can.h"
#include "hal/hal_gpio.h"

#include "driver/drv_adc.h"
#include "driver/drv_pwm.h"
#include "driver/drv_rtc.h"
#include "driver/drv_uart_imu.h"
#include "driver/drv_can.h"

#include "middleware/mid_filter.h"
#include "middleware/mid_convert.h"

#include "app/swc_throttle.h"
#include "app/swc_brake.h"
#include "app/swc_brake_latch.h"
#include "app/swc_start_safety.h"
#include "app/swc_drive.h"
#include "app/swc_display.h"
#include "app/swc_reverse.h"

#include "app_schedule.h"

#endif /* VCU_API_H */
