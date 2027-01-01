/* swc_drive.h —— 驱动输出控制 SWC */
#ifndef SWC_DRIVE_H
#define SWC_DRIVE_H

byte drive_output_allowed(void);
word apply_brake_derate(word requested_throttle);
word ramp_throttle_toward(word current_throttle, word target_throttle);
void calc_front_rear_drive(word base_percent, word *front_percent, word *rear_percent);
void process_control_20ms(void);

#endif
