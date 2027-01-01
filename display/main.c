/* main.c —— 入口：板级初始化 + 显示初始化 + 调度循环
 * 由现有 yb26BAHA（32脚仪表转发程序）main()（232-391 行）拆出：初始化块归 HAL，显示初始化归 SWC，主循环体移入 app_schedule.c。
 */
#include <hidef.h>
#include "derivative.h"
#include "display_api.h"

void main(void)
{
    Hal_SystemInit();        /* 看门狗/时钟/端口/SCI/RTC/上电等待（原 234-311 行） */
    App_DisplayInit();       /* 背景图/背光/分步重画请求/刷新标志（原 320-332 行） */

    for (;;)
    {
        App_Schedule_Run();  /* 原主循环体（336-389 行）：喂狗 + 按需刷新屏幕 */
    }
}
