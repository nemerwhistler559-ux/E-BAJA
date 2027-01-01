/* display_globals.h —— 全局变量 extern 声明 */
#ifndef DISPLAY_GLOBALS_H
#define DISPLAY_GLOBALS_H

extern byte sci_js[20];
extern byte sci_fs[8];
extern byte sci_fs1[64];

extern word line_disp_mm;
extern word total_current_da;
extern word fault_word;
extern byte small_bat_tenth;
extern byte battery_high_temp;

extern byte txt_title[8], txt_travel[4], txt_bat[6], txt_curr[6];
extern byte txt_bat_high_temp[10];
extern byte txt_fault[4], txt_ok[4], txt_ok_pad[8], txt_fault_word[8];
extern byte value_buf[10];

extern byte xs_bz;
extern byte lcd_full_redraw_pending;
extern byte lcd_force_value_update;
extern byte lcd_static_redraw_pending;
extern byte lcd_static_redraw_step;

#endif
