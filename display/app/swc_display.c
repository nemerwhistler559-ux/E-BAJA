/* swc_display.c —— 显示内容 SWC：整屏/分步标签绘制、数据变化才刷新（新旧值比较）
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：应用层 SWC
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

/* App_DisplayInit —— 屏幕初始化序列 + 刷新标志（原 main 320-332 行） */
void App_DisplayInit(void)
{
  lcd_picture(LCD_PIC_ID);
  delay(4);
  lcd_backlight(0x40);

  /*
   * 不再上电后立刻连续发送所有中文标签。
   * 这里只提出“分步重画”请求，真正一行一行发送放到主循环里；
   * 后续收到主控数据后还会周期性补画，防止脱机上电时前几条命令丢失。
   */
  lcd_static_redraw_pending = 5;   /* 5 行标签只快速画 1 轮，避免挡住数值刷新 */
  lcd_static_redraw_step = 0;
  lcd_force_value_update = 1;
  xs_bz = 1;
}


void lcd_draw_static(void)
{
  byte i;
  for(i=0;i<5;i++)
  {
    lcd_draw_static_step(i);
    delay1(5);
  }
}

void lcd_draw_static_step(byte step)
{
  switch(step)
  {
    case 0:
      lcd_text55_raw(55,  50, FONT_DOTS_BIG, COLOR_CYAN,  txt_travel,          4);  /* 行程 */
      break;
    case 1:
      lcd_text55_raw(55, 110, FONT_DOTS_BIG, COLOR_CYAN,  txt_bat,             6);  /* 小电池 */
      break;
    case 2:
      lcd_text55_raw(55, 170, FONT_DOTS_BIG, COLOR_CYAN,  txt_curr,            6);  /* 总电流 */
      break;
    case 3:
      lcd_text55_raw(55, 230, FONT_DOTS_BIG, COLOR_CYAN,  txt_bat_high_temp,  10);  /* 电池最高温 */
      break;
    default:
      lcd_text55_raw(55, 290, FONT_DOTS_BIG, COLOR_CYAN,  txt_fault,           4);  /* 故障 */
      break;
  }
}

void lcd_update_values(void)
{
  word mm, cur, fw;
  byte bat;
  byte bat_temp;

  /*
   * 记录上一次已经显示到屏幕上的数值。
   * 这样主循环即使被定时中断叫醒，也不会每次都重画屏幕。
   * 只有某个数据真的变化时，才重写那一行数字。
   */
  static byte first_update = 1;
  static word last_mm = 0;
  static word last_cur = 0;
  static word last_fw = 0;
  static byte last_bat = 0;
  static byte last_bat_temp = 0;

  DisableInterrupts;
  mm = line_disp_mm;
  cur = total_current_da;
  bat = small_bat_tenth;
  bat_temp = battery_high_temp;
  fw = fault_word;
  EnableInterrupts;

  /*
   * 重要修改：
   *   这里不再调用 lcd_restore_region() 恢复背景。
   *
   * 原来的刷新方式是：
   *   先把背景恢复出来 -> 再写数字。
   * 这样每次刷新都会看到“背景/黑底/文字”一起闪。
   *
   * 现在的刷新方式是：
   *   数值变化时，直接用固定长度字符串覆盖旧数字。
   *   因为 0x55 写字本身会带背景色，所以旧数字会被覆盖掉，
   *   不需要先擦背景。
   *
   * 另外，动态数值不用 lcd_text55() 的阴影版本，而是用 lcd_text55_raw()。
   * 这样每行只发送一次文字指令，减少闪烁。
   */

  if(first_update || lcd_force_value_update || mm != last_mm)
  {
    fmt_travel(mm);
    lcd_text55_raw(330,  50, FONT_DOTS_BIG, COLOR_WHITE, value_buf, 8);
    last_mm = mm;
  }

  if(first_update || lcd_force_value_update || bat != last_bat)
  {
    fmt_battery(bat);
    lcd_text55_raw(330, 110, FONT_DOTS_BIG, COLOR_WHITE, value_buf, 6);
    last_bat = bat;
  }

  if(first_update || lcd_force_value_update || cur != last_cur)
  {
    fmt_current(cur);
    lcd_text55_raw(330, 170, FONT_DOTS_BIG, COLOR_WHITE, value_buf, 7);
    last_cur = cur;
  }

  if(first_update || lcd_force_value_update || bat_temp != last_bat_temp)
  {
    /* 电池/BMS 温度：主控注释写的是实际温度 = bat_htem - 40 */
    fmt_temp(bat_temp, 1);
    lcd_text55_raw(330, 230, FONT_DOTS_BIG, COLOR_WHITE, value_buf, 5);
    last_bat_temp = bat_temp;
  }

  if(first_update || lcd_force_value_update || fw != last_fw)
  {
    fmt_fault(fw);
    if(fw == 0x0304)
      lcd_text55_raw(330, 290, FONT_DOTS_BIG, COLOR_GREEN, txt_ok_pad, 8);
    else
      lcd_text55_raw(330, 290, FONT_DOTS_BIG, COLOR_RED, txt_fault_word, 8);
    last_fw = fw;
  }

  first_update = 0;
  lcd_force_value_update = 0;
}
