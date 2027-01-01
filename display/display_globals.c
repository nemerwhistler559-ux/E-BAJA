/* display_globals.c —— 缓冲区/车辆数据/字模字节/刷新标志（原文件 101-202 行迁出；5 个文件级 static 改为全局链接） */
#include <hidef.h>
#include "derivative.h"
#include "display_globals.h"

#pragma DATA_SEG DEFAULT

/* ============================ 串口收发缓冲区 ============================ */

/*
 * sci_js：SCI2 接收缓冲区。
 * 主控发来的 14 字节帧先临时存到这里，收满后再解析。
 */
byte sci_js[20] = {0};

/*
 * sci_fs：保留的发送缓冲区。
 * 原旧程序里用于 485 查询压力传感器；当前显示程序基本不用它。
 * 保留它是为了不大改原程序结构。
 */
byte sci_fs[8] = {0x01,0x03,0x00,0x04,0x00,0x01,0xC5,0xCB};

/*
 * sci_fs1：保留的液晶屏发送缓冲区。
 * 当前很多指令是直接 send1_sj() 逐字节发送，sci_fs1 主要兼容旧 send1()。
 */
byte sci_fs1[64] = {0};

/* ============================ 从主控接收来的车辆数据 ============================ */

word line_disp_mm = 0;       /* 行程/线位移，单位 mm，显示时换算成 cm */
word total_current_da = 0;   /* 总电流，单位 0.1A；例如 1234 表示 123.4A */
word fault_word = 0xFFFF;    /* 主控状态/故障字；0x0304 当前按“正常”处理 */
byte small_bat_tenth = 0;    /* 小电池电压，单位 0.1V；例如 123 表示 12.3V */
byte battery_high_temp = 0;  /* 电池最高温，来自主控 byte4；BMS 原始值通常需要 -40 才是摄氏度 */

/* ============================ 中文字符串：GB2312 编码字节 ============================
 *
 * 迪文 0x55 指令发送的是字节，不是 C 语言字符串。
 * 所以中文不能直接写成 "行程" 这种形式，而是写成 GB2312 内码字节。
 *
 * GB2312 对照：
 *   巴哈仪表 = B0 CD B9 FE D2 C7 B1 ED    （备用，当前不显示）
 *   行程     = D0 D0 B3 CC
 *   小电池   = D0 A1 B5 E7 B3 D8
 *   总电流     = D7 DC B5 E7 C1 F7
 *   电池最高温 = B5 E7 B3 D8 D7 EE B8 DF CE C2
 *   故障       = B9 CA D5 CF
 *   正常       = D5 FD B3 A3
 */
byte txt_title[8]  = {0xB0,0xCD,0xB9,0xFE,0xD2,0xC7,0xB1,0xED}; /* 巴哈仪表：备用，当前不显示 */
byte txt_travel[4] = {0xD0,0xD0,0xB3,0xCC};                     /* 行程 */
byte txt_bat[6]    = {0xD0,0xA1,0xB5,0xE7,0xB3,0xD8};           /* 小电池 */
byte txt_curr[6]   = {0xD7,0xDC,0xB5,0xE7,0xC1,0xF7};           /* 总电流 */
byte txt_bat_high_temp[10] = {0xB5,0xE7,0xB3,0xD8,0xD7,0xEE,0xB8,0xDF,0xCE,0xC2}; /* 电池最高温 */
byte txt_fault[4]  = {0xB9,0xCA,0xD5,0xCF};                     /* 故障 */
byte txt_ok[4]     = {0xD5,0xFD,0xB3,0xA3};                     /* 正常 */
byte txt_ok_pad[8]  = {0xD5,0xFD,0xB3,0xA3,' ',' ',' ',' '};     /* 正常+空格，用来覆盖旧故障码 */
byte txt_fault_word[8] = {0xB9,0xCA,0xD5,0xCF,'0','0','0','0'}; /* 故障0000，后4位会被替换成十六进制故障码 */

/* value_buf：数值显示缓存，例如 "60.00cm"、"12.3V"、"123.4A"、" 25C " */
byte value_buf[10] = {' ',' ',' ',' ',' ',' ',' ',' ',' ',' '};

#pragma DATA_SEG __SHORT_SEG MY_ZEROPAGE

/*
 * xs_bz：显示刷新标志。
 *   1 = 需要刷新屏幕数值
 *   0 = 暂时不刷新
 *
 * 这个变量上电时默认为 1；之后收到主控新数据时由 SCI2 接收中断置 1，主循环刷新后清 0。
 */
byte xs_bz = 1;

/*
 * lcd_full_redraw_pending：整屏补画请求计数。
 *
 * 脱离调试盒后，小芯片可能比迪文屏启动得更快：
 *   小芯片已经把中文标签发出去了，但迪文屏还没完成上电初始化，
 *   结果这些命令被屏忽略，只剩后续偶尔刷新的数字/单位能看到。
 *
 * 所以收到主控前几帧有效数据后，让主循环再补画几次整屏。
 * 这样即使第一次上电命令丢了，后面屏准备好以后也能重新显示中文。
 */
byte lcd_full_redraw_pending = 0;

/*
 * lcd_force_value_update：强制重画所有动态数值。
 *
 * 因为 lcd_update_values() 平时只在数据变化时刷新，
 * 如果刚刚执行过 lcd_picture() 清了屏，而数据又没有变化，
 * 就需要这个标志强制把所有数值再画一遍。
 */
byte lcd_force_value_update = 1;

/*
 * lcd_static_redraw_pending / lcd_static_redraw_step：中文标签分步重画控制。
 *
 * 之前 lcd_draw_static() 会连续发送很多条中文指令。
 * 实车脱离调试盒后，屏幕上电/串口接收缓冲可能跟不上，
 * 结果前面的中文标签被丢掉，只剩后面运行中刷新的数字能看到。
 *
 * 现在改成“每次主循环只画一行标签”，画完一行后延时一下，
 * 让迪文屏有时间处理上一条指令。这样比一次性全发更稳。
 */
byte lcd_static_redraw_pending = 0;
byte lcd_static_redraw_step = 0;
