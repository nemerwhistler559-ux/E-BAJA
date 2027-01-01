/* swc_display.h —— 仪表显示 SWC */
#ifndef SWC_DISPLAY_H
#define SWC_DISPLAY_H

void App_DisplayInit(void);
void lcd_draw_static(void);
void lcd_draw_static_step(byte step);
void lcd_update_values(void);

#endif
