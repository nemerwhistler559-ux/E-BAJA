/* drv_dwin.h —— 迪文屏设备驱动（T5UIC2 指令集） */
#ifndef DRV_DWIN_H
#define DRV_DWIN_H

void lcd_tail(void);
void lcd_word(word v);
void lcd_picture(byte pic);
void lcd_backlight(byte level);
void lcd_restore_region(word xs, word ys, word xe, word ye);
void lcd_text55_raw(word x, word y, byte dots, word color, byte *s, byte len);
void lcd_text55(word x, word y, byte dots, word color, byte *s, byte len);

#endif
