/* app_schedule.c —— 调度：当前=超级循环按需刷新序列（xs_bz 标志驱动）
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：调度层
 */
#include <hidef.h>
#include "derivative.h"
#include "../display_api.h"

/* App_Schedule_Run —— 原 main 的 for(;;) 主循环体（336-389 行）原样迁出：
 * 喂狗 → 分步画中文标签 / 补画整屏 / 数据刷新（按 xs_bz 标志）。*/
void App_Schedule_Run(void)
{
  {
    __RESET_WATCHDOG();

    /*
     * 最高优先级：分步慢速画中文标签。
     * 每次只画一行，避免迪文屏缓冲区被连续中文指令冲掉。
     */
    if(lcd_static_redraw_pending > 0)
    {
      lcd_draw_static_step(lcd_static_redraw_step);

      lcd_static_redraw_step++;
      if(lcd_static_redraw_step >= 5)
      {
        lcd_static_redraw_step = 0;

        /*
         * 一轮中文标签画完后，马上强制刷新全部数值。
         * 这样不会出现“只看到字、长时间没有数据”的现象。
         */
        lcd_force_value_update = 1;
        lcd_update_values();
        xs_bz = 0;
      }

      DisableInterrupts;
      lcd_static_redraw_pending--;
      EnableInterrupts;

      /* 用短延时即可。上一版用 delay(2) 太慢，会明显拖住数值刷新。 */
      delay1(5);
    }
    /*
     * 收到主控数据后请求补画。
     * 这里不反复 lcd_picture() 清整屏，否则刚显示出来的数字/标签又会被清掉；
     * 只安排中文标签分步画一轮，并强制数值重画。
     */
    else if(lcd_full_redraw_pending > 0)
    {
      DisableInterrupts;
      lcd_full_redraw_pending--;
      EnableInterrupts;

      lcd_backlight(0x40);
      lcd_static_redraw_pending = 5;
      lcd_static_redraw_step = 0;
      lcd_force_value_update = 1;
      xs_bz = 1;
    }
    else if(xs_bz == 1)
    {
      xs_bz = 0;
      lcd_update_values();
    }
}
