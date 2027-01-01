/* swc_start_safety.h —— 启动与安全回路 SWC */
#ifndef SWC_START_SAFETY_H
#define SWC_START_SAFETY_H

void update_imu_safety(void);
byte safety_loop_is_closed(void);
void stop_for_open_safety_loop(void);
void update_start_safety(void);

#endif
