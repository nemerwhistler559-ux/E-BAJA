/* display_config.h —— 迪文屏参数/颜色宏（原文件 67-99 行原样迁出） */
#ifndef DISPLAY_CONFIG_H
#define DISPLAY_CONFIG_H

/* ============================ 迪文显示参数 ============================ */

#define LCD_PIC_ID        0x01    /* 上电后显示的背景图片编号：01.bmp */

/*
 * DWIN_LIB_UNUSED：保留宏。当前使用 0x55 标准文字指令，不再手动选择字库。
 * 这里用 0x1D，也就是十进制 29，对应工程里的 29-GB2312_32_宋体.hzk。
 * 这个字库可以显示 32点阵中文；ASCII 字符显示为半宽字符。
 */
#define DWIN_LIB_UNUSED    0x1D    /* 保留：当前 0x55 方式不使用 */

/*
 * 0x55 指令的显示模式：
 *   0x01 = GB2312 编码 + 不显示背景色。
 *
 * 重要说明：
 *   之前这里写过 0x81。通用 HMI 指令集里 bit7 有“前景色显示”的说法，
 *   但本屏使用的是 T5UIC2，T5UIC2 开发指南中 0x55 的 Mode.bit7 是未定义，
 *   Mode.bit6 才是“是否显示背景色”。
 *   所以 T5UIC2 上建议用 0x01：GB2312 编码、不画背景底。
 *   如果用 0x81，部分 T5UIC2 屏可能直接不显示文字。
 */
#define DWIN_MODE_UNUSED   0x01    /* 保留：当前 0x55 方式不使用 */

#define FONT_DOTS_BIG     0x20    /* 0x20 = 32点阵字体 */

/* 迪文屏使用 RGB565 颜色格式 */
#define COLOR_WHITE       0xFFFF
#define COLOR_GREEN       0x07E0
#define COLOR_RED         0xF800
#define COLOR_YELLOW      0xFFE0
#define COLOR_CYAN        0x07FF
#define COLOR_BLACK       0x0000

#endif /* DISPLAY_CONFIG_H */
