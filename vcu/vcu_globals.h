/* vcu_globals.h —— 全局变量 extern 声明 */
#ifndef VCU_GLOBALS_H
#define VCU_GLOBALS_H

/* const 标定值（定义在 vcu_globals.c） */
extern const word al_min, ar_min, al_max, ar_max;
extern const word ad_offset, ad_span, line_max_mm;
extern const word cur_ad_offset, cur_ad_span;
extern const word vol_ad[8];

/* DATA_SEG DEFAULT 变量 */
extern byte imu_sensor_fault;
extern byte start_brake_confirm_ticks;
extern word zhad_sju[4];
extern byte rx_data[8];
extern volatile ulong ar_data, al_data;
extern volatile byte ar_can_age, al_can_age;
extern byte bat_htem;
extern volatile word bms_voltage_dv;
extern volatile signed int bms_current_da;
extern volatile word bms_soc_tenth;
extern volatile word bms_alarm_code;
extern volatile byte bms_charging_request;
extern volatile byte bms_status;
extern volatile byte bms_data_age, bms_status_age;
extern volatile signed int imu_roll_raw, imu_pitch_raw, imu_roll_deg10, imu_pitch_deg10;
extern volatile signed int imu_roll_zero_deg10, imu_pitch_zero_deg10;
extern volatile byte imu_angle_valid, imu_zero_set, imu_age_ticks;
extern byte sci_fs[16];
extern byte sci_js[8];
extern volatile byte fs_bz;
extern volatile word line_ad_raw, current_ad_raw;
extern word br_jg, line_ad, line_disp_mm, cur_ad, total_current_da;
extern word front_cmd, rear_cmd;
extern byte ym_bz, ym_js, ym_recovery_ticks;
extern word X, ym_xz;
extern volatile word dbg_right_raw, dbg_left_raw;
extern volatile byte dbg_throttle_reason;
extern volatile word dbg_front_percent, dbg_rear_percent, dbg_front_val, dbg_rear_val;
extern volatile word dbg_pwm_write_count;
extern byte ym_gz1, ym_gz2, ym_gz3;
extern word ar_ks, al_ks;
extern byte br_bz, brake_stage, brake_lock, brake_signal_active;
extern byte brake_unlock_ticks, brake_priority_ticks, brake_priority_lock, brake_priority_rearm;
extern byte brake_sensor_fault, brake_sensor_fault_ticks, adc_sample_fault;
extern word brake_percent;
extern byte start_bz;
extern volatile byte ready_led_pulse_ticks;
extern volatile byte throttle_data_ready;
extern volatile byte buzzer_ticks;
extern byte zh_jg, scs_bz;
extern byte reverse_candidate, reverse_active, reverse_debounce_ticks;
extern word vol_cs;
extern byte vol_jg;

/* MY_ZEROPAGE 变量 */
extern volatile byte ds_bz;
extern word ym_mb, ym_dq;

#endif /* VCU_GLOBALS_H */
