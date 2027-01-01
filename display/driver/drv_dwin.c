/* drv_dwin.c —— 迪文 T5UIC2 串口屏设备驱动：帧尾/像素/背景图/背光/区域恢复/0x55 文字指令
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

void lcd_tail(void)
{
  send1_sj(0xCC);
  send1_sj(0x33);
  send1_sj(0xC3);
  send1_sj(0x3C);
}

void lcd_word(word v)
{
  send1_sj((byte)(v >> 8));
  send1_sj((byte)(v & 0x00FF));
}

void lcd_picture(byte pic)
{
  send1_sj(0xAA);
  send1_sj(0x70);
  send1_sj(pic);
  lcd_tail();
  delay1(2);
}

void lcd_backlight(byte level)
{
  send1_sj(0xAA);
  send1_sj(0x5F);
  send1_sj(level);
  lcd_tail();
  delay1(1);
}

void lcd_restore_region(word xs, word ys, word xe, word ye)
{
  send1_sj(0xAA);
  send1_sj(0x71);
  send1_sj(LCD_PIC_ID);
  lcd_word(xs);
  lcd_word(ys);
  lcd_word(xe);
  lcd_word(ye);
  lcd_word(xs);
  lcd_word(ys);
  lcd_tail();
  delay1(1);
}

void lcd_text55_raw(word x, word y, byte dots, word color, byte *s, byte len)
{
  byte i;
  byte n;

  /*
   * 使用原程序的风格：先把一条完整的迪文指令装入 sci_fs1[] 数组，
   * 然后调用 send1(n) 一次性发出去。
   *
   * 第一步：设置当前调色板。
   *   AA 40 <前景色2字节> <背景色2字节> CC 33 C3 3C
   *
   * 说明：
   *   之前看到蓝色底，通常是背景色调色板仍为默认蓝色导致的。
   *   这里每次写字前都把背景色设为黑色，避免蓝底。
   */
  sci_fs1[0] = 0xAA;
  sci_fs1[1] = 0x40;
  sci_fs1[2] = (byte)(color >> 8);
  sci_fs1[3] = (byte)(color & 0x00FF);
  sci_fs1[4] = (byte)(COLOR_BLACK >> 8);
  sci_fs1[5] = (byte)(COLOR_BLACK & 0x00FF);
  sci_fs1[6] = 0xCC;
  sci_fs1[7] = 0x33;
  sci_fs1[8] = 0xC3;
  sci_fs1[9] = 0x3C;
  send1(10);

  /*
   * 第二步：发送 0x55 标准 32x32 GB2312 字符串显示指令。
   *   AA 55 XH XL YH YL <GB2312字符串> CC 33 C3 3C
   *
   * 这个 0x55 指令就是原工程 hpm_3.c 一直使用的写字符方式。
   * 先不用 0x98，是为了避开 T5UIC2 上 0x98 字库/Mode 兼容性问题。
   */
  sci_fs1[0] = 0xAA;
  sci_fs1[1] = 0x55;
  sci_fs1[2] = (byte)(x >> 8);
  sci_fs1[3] = (byte)(x & 0x00FF);
  sci_fs1[4] = (byte)(y >> 8);
  sci_fs1[5] = (byte)(y & 0x00FF);

  for(i=0;i<len;i++)
    sci_fs1[6+i] = s[i];

  n = 6 + len;
  sci_fs1[n++] = 0xCC;
  sci_fs1[n++] = 0x33;
  sci_fs1[n++] = 0xC3;
  sci_fs1[n++] = 0x3C;

  send1(n);
  delay1(2);
}

void lcd_text55(word x, word y, byte dots, word color, byte *s, byte len)
{
  if(color != COLOR_BLACK)
    lcd_text55_raw(x + 2, y + 2, dots, COLOR_BLACK, s, len);
  lcd_text55_raw(x, y, dots, color, s, len);
}
