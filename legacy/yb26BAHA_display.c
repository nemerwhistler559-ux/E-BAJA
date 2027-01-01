
/*
 * 文件名：yb26BAHA.c
 * 作用：32脚 MC9S08DZ60 小芯片程序，用来把 64脚主控发来的车辆数据转发到迪文串口屏显示。
 *
 * ============================ 硬件连接关系 ============================
 *
 *  64脚 DZ60 主控芯片  --SCI2串口-->  32脚 DZ60小芯片  --SCI1串口-->  迪文T5UIC2串口屏
 *      2025VCU _3.c                     本文件 yb26BAHA.c                 4寸 480x800屏
 *
 * 本程序只负责“小芯片 -> 液晶屏”的显示逻辑，以及“小芯片接收主控数据”的解析逻辑。
 * 注意：按当前要求，本程序不修改、不依赖修改 BMP 图片文件和 CFG 配置文件。
 *
 * ============================ 数据刷新流程 ============================
 *
 * 1. 主控每隔一段时间通过 SCI2 发 14 字节数据帧给本小芯片。
 * 2. 本小芯片在 SCI2 接收中断 Sci2rx() 里接收完整一帧。
 * 3. 校验通过后，更新全局变量：
 *      line_disp_mm      行程，单位 mm
 *      small_bat_tenth   小电池电压，单位 0.1V，例如 123 表示 12.3V
 *      total_current_da  总电流，单位 0.1A，例如 1234 表示 123.4A
 *      battery_high_temp 电池最高温，主控 0x03 帧 byte4
 *      fault_word        故障/状态字
 * 4. 置位 xs_bz=1，通知主循环检查是否需要刷新屏幕。
 * 5. lcd_update_values() 会比较新旧数值：只有数据变化的那一行才会重写。
 *
 * ============================ 迪文屏显示方式 ============================
 *
 * 本程序使用的迪文指令：
 *
 * AA 70 <Pic_ID> CC 33 C3 3C
 *      显示指定背景图片。Pic_ID=0x01 表示显示 01.bmp。
 *
 * AA 5F <PWM_T> CC 33 C3 3C
 *      设置背光亮度。0x40 是较高亮度。
 *
 * AA 71 <Pic_ID> <Xs,Ys> <Xe,Ye> <X,Y> CC 33 C3 3C
 *      从背景图片里复制一块区域到当前屏幕。
 *      本程序用它来“擦除旧数字”：刷新数值前，先把对应区域恢复成背景图。
 *
 * AA 98 <X,Y> <Lib_ID> <Mode> <Dots> <Fcolor> <Bcolor> <String> CC 33 C3 3C
 *      使用指定字库显示字符串。
 *      当前正式显示改用 0x55 标准文字指令，并在写字前设置背景色为黑色，避免蓝色背景底。
 *
 * ============================ 当前界面布局 ============================
 *
 * 当前逻辑坐标按横屏 800x480 理解：
 *
 *      标签 x=55，数值 x=330
 *      行程       y=50
 *      小电池     y=110
 *      总电流     y=170
 *      电池最高温 y=230
 *      故障       y=290
 *
 * “巴哈仪表”标题已经按要求不显示。
 *
 * 如果实际屏幕里图片方向不对，而又不想动 BMP/CFG 文件，后续只需要在本文件里调整
 * lcd_draw_static() 和 lcd_update_values() 里面的文字坐标即可。
 */

#include <hidef.h>          /* CodeWarrior/HCS08 中断和看门狗相关宏 */
#include "derivative.h"    /* MC9S08DZ60 寄存器定义 */

#pragma CONST_SEG DEFAULT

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
static byte xs_bz = 1;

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
static byte lcd_full_redraw_pending = 0;

/*
 * lcd_force_value_update：强制重画所有动态数值。
 *
 * 因为 lcd_update_values() 平时只在数据变化时刷新，
 * 如果刚刚执行过 lcd_picture() 清了屏，而数据又没有变化，
 * 就需要这个标志强制把所有数值再画一遍。
 */
static byte lcd_force_value_update = 1;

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
static byte lcd_static_redraw_pending = 0;
static byte lcd_static_redraw_step = 0;

/* ============================ 函数声明 ============================ */

void delay1(byte);
void delay(byte);
void send1(byte);
void send1_sj(byte);
void send2(byte);
void send2_sj(byte);

void lcd_tail(void);
void lcd_word(word v);
void lcd_picture(byte pic);
void lcd_backlight(byte level);
void lcd_restore_region(word xs, word ys, word xe, word ye);
void lcd_text55_raw(word x, word y, byte dots, word color, byte *s, byte len);
void lcd_text55(word x, word y, byte dots, word color, byte *s, byte len);
void lcd_draw_static(void);
void lcd_draw_static_step(byte step);
void lcd_update_values(void);
void fmt_travel(word mm);
void fmt_battery(byte tenth);
void fmt_current(word da);
void fmt_temp(byte raw, byte minus40);
void fmt_fault(word fw);
byte hex_digit(byte v);

/* ============================ 主函数 ============================ */

void main(void)
{
  DisableInterrupts;

  /*
   * 看门狗/系统选项配置。
   * SOPT1/SOPT2 与原程序保持一致，不在这里展开修改。
   */
  SOPT1 = 0b11011000;
  SOPT2 = 0b00000000;

  /* 等待内部时钟 FLL 锁定，锁定前持续喂狗，防止复位 */
  while(!MCGSC_LOCK){__RESET_WATCHDOG();}

  /*
   * 端口初始化。
   * 当前小芯片主要使用：
   *   PTE0/TXD1 -> 迪文屏 DIN
   *   PTE1/RXD1 -> 迪文屏 DOUT（当前基本不用）
   *   PTE6/TXD2 -> 主控/485方向发送（当前主要接收主控）
   *   PTE7/RXD2 -> 接收主控数据
   *   PTE5      -> 485方向控制脚，保留旧程序用法
   */
  PTADD = 0b11111111;
  PTAD = 0x00;

  PTBDD = 0b11111111;
  PTBD = 0x00;

  PTDDD = 0b11111111;
  PTDD = 0x00;

  PTEDD = 0b01111101;
  PTEPE = 0b10000010;
  PTED = 0x00;

  PTGDD = 0b01111101;
  PTGPE = 0b00000010;
  PTGD = 0x00;

  /* 内部时钟微调，沿用原程序参数 */
  MCGTRM = 0xA8;
  MCGSC &= 0xFE;
  delay(1);

  /*
   * SCI1：小芯片 -> 迪文液晶屏
   * 波特率 9600bps：8MHz / (16 * 52)，52 = 0x34。
   */
  SCI1BDH = 0;
  SCI1BDL = 0x34;
  SCI1C1 = 0;
  SCI1C2_TE = 1;
  SCI1C2_RE = 1;

  /*
   * SCI2：64脚主控 -> 小芯片
   * 波特率同样 9600bps。
   * RIE=1 打开接收中断，收到每个字节都会进入 Sci2rx()。
   */
  SCI2BDH = 0;
  SCI2BDL = 0x34;
  SCI2C1 = 0;
  SCI2C2_TE = 1;
  SCI2C2_RE = 1;
  SCI2C2_RIE = 1;

  /* RTC 只维护自己的节拍；当前刷新由 Sci2rx() 收到有效新帧后置 xs_bz，避免无数据时反复重画。 */
  RTCMOD = 0x00;
  RTCSC = 0b00011101;

  /*
   * 等待迪文屏上电初始化完成。
   *
   * 脱离调试盒独立上电时，小芯片启动可能比屏幕快很多；
   * 如果这里等待不够，前面的中文标签命令会被屏忽略。
   * 所以这里适当加长等待时间；后面收到主控数据后还会补画整屏。
   */
  delay(40);
  EnableInterrupts;

  /*
   * 屏幕初始化流程：
   * 1. 显示背景图片 01.bmp
   * 2. 设置背光
   * 3. 画固定中文标签
   * 4. 立即刷新一次数值
   */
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

  /* 主循环：只做喂狗和按需刷新屏幕 */
  for(;;)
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
}

/* ============================ 迪文屏底层发送函数 ============================ */

/* 迪文所有普通指令都以 CC 33 C3 3C 作为帧尾 */
void lcd_tail(void)
{
  send1_sj(0xCC);
  send1_sj(0x33);
  send1_sj(0xC3);
  send1_sj(0x3C);
}

/*
 * 向迪文屏发送 16位数据。
 * 迪文文档规定：坐标、颜色等 16位数据全部高字节先发。
 */
void lcd_word(word v)
{
  send1_sj((byte)(v >> 8));
  send1_sj((byte)(v & 0x00FF));
}

/* 显示整屏背景图片：AA 70 <Pic_ID> CC 33 C3 3C */
void lcd_picture(byte pic)
{
  send1_sj(0xAA);
  send1_sj(0x70);
  send1_sj(pic);
  lcd_tail();
  delay1(2);
}

/* 设置背光亮度：AA 5F <level> CC 33 C3 3C，level 最大通常为 0x40 */
void lcd_backlight(byte level)
{
  send1_sj(0xAA);
  send1_sj(0x5F);
  send1_sj(level);
  lcd_tail();
  delay1(1);
}

/*
 * 恢复背景区域，用来擦除旧数字。
 *
 * 为什么要这样做？
 *   迪文文字没有透明擦除功能。旧数字如果比新数字长，会留下残影。
 *   所以刷新某个数值前，先从背景图片 01.bmp 里把这个矩形区域复制回来，
 *   相当于把旧数字擦掉，然后再写新数字。
 *
 * 参数含义：
 *   xs,ys = 要恢复区域左上角
 *   xe,ye = 要恢复区域右下角
 *   目标位置同样是 xs,ys，所以恢复到原位置。
 */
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

/*
 * 直接发送 0x55 文字显示指令，不带阴影。
 *
 * x,y    ：文字左上角坐标
 * dots   ：字体点阵大小，这里一般是 0x20 = 32点阵
 * color  ：文字颜色，RGB565
 * s,len  ：要显示的字节数组和字节长度。中文是 GB2312 两字节一个字。
 *
 * 注意：当前不用 0x98 的 Mode 参数。
 */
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

/*
 * 带阴影的文字显示。
 *
 * 为了让黑色背景和车身图片上都能看清文字，先在右下角偏移 2 个像素画一遍黑色，
 * 再在原坐标画正式颜色。这样看起来像文字有黑色描边/阴影。
 */
void lcd_text55(word x, word y, byte dots, word color, byte *s, byte len)
{
  if(color != COLOR_BLACK)
    lcd_text55_raw(x + 2, y + 2, dots, COLOR_BLACK, s, len);
  lcd_text55_raw(x, y, dots, color, s, len);
}

/* ============================ 界面绘制函数 ============================ */

/*
 * 画固定不变的中文标签。
 *
 * 当前不显示标题“巴哈仪表”。
 * 如果以后要恢复标题，可以加回：
 *   lcd_text55(300, 25, FONT_DOTS_BIG, COLOR_YELLOW, txt_title, 8);
 */
void lcd_draw_static(void)
{
  byte i;
  for(i=0;i<5;i++)
  {
    lcd_draw_static_step(i);
    delay1(5);
  }
}

/*
 * 分步画固定中文标签。
 *
 * 这里故意使用 lcd_text55_raw()，不使用带阴影的 lcd_text55()：
 *   1. 每个标签只发一条文字指令，串口负担小；
 *   2. 避免“黑色阴影发成功、彩色文字丢失”导致看起来像没显示。
 */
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

/*
 * 刷新动态数值。
 *
 * 当前动态显示 5 行：
 *   行程、小电池、总电流、电池最高温、故障状态。
 *
 * 每一行刷新步骤相同：
 *   1. 先判断该数值和上一次显示值是否不同；
 *   2. 不同才把数值格式化到 value_buf；
 *   3. 用 0x55 重新显示新数字。
 *
 * DisableInterrupts/EnableInterrupts 的原因：
 *   line_disp_mm、total_current_da、fault_word 等变量会在 SCI2 中断里更新。
 *   主循环读取这些 16位变量时，如果刚好中断改了一半，可能读到错误值。
 *   所以先关中断复制到局部变量，再开中断。
 */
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

/* ============================ 数值格式化函数 ============================ */

/*
 * 行程格式化。
 * 输入：mm，单位毫米，范围限制 0~600。
 * 输出：value_buf = "60.00cm" 这种格式。
 *
 * 换算关系：
 *   600mm = 60.00cm
 *   所以 v = mm * 10，显示时按 XX.XXcm 拆位。
 */
void fmt_travel(word mm)
{
  word v;
  if(mm > 600) mm = 600;
  v = mm * 10;
  value_buf[0] = (byte)(v / 1000) + '0';
  value_buf[1] = (byte)((v % 1000) / 100) + '0';
  value_buf[2] = '.';
  value_buf[3] = (byte)((v % 100) / 10) + '0';
  value_buf[4] = (byte)(v % 10) + '0';
  value_buf[5] = 'c';
  value_buf[6] = 'm';
  value_buf[7] = ' ';
  if(value_buf[0] == '0') value_buf[0] = ' ';
}

/*
 * 小电池电压格式化。
 * 输入 tenth：0.1V 单位，例如 123 表示 12.3V。
 * 输出格式："12.3V"。
 */
void fmt_battery(byte tenth)
{
  if(tenth > 199) tenth = 199;
  value_buf[0] = (byte)(tenth / 100) + '0';
  value_buf[1] = (byte)((tenth % 100) / 10) + '0';
  value_buf[2] = '.';
  value_buf[3] = (byte)(tenth % 10) + '0';
  value_buf[4] = 'V';
  value_buf[5] = ' ';
  if(value_buf[0] == '0') value_buf[0] = ' ';
}

/*
 * 总电流格式化。
 * 输入 da：0.1A 单位，例如 1234 表示 123.4A。
 * 输出格式："123.4A"。
 */
void fmt_current(word da)
{
  if(da > 2000) da = 2000;
  value_buf[0] = (byte)(da / 1000) + '0';
  value_buf[1] = (byte)((da % 1000) / 100) + '0';
  value_buf[2] = (byte)((da % 100) / 10) + '0';
  value_buf[3] = '.';
  value_buf[4] = (byte)(da % 10) + '0';
  value_buf[5] = 'A';
  value_buf[6] = ' ';
  if(value_buf[0] == '0') value_buf[0] = ' ';
  if(value_buf[0] == ' ' && value_buf[1] == '0') value_buf[1] = ' ';
}

/*
 * 温度格式化。
 *
 * raw     ：主控发来的 1 字节温度原始值。
 * minus40 ：1 表示显示 raw-40；0 表示直接显示 raw。
 *
 * 为什么有 minus40？
 *   主控 2025VCU_3.c 中电池最高温注释写着“实际电池温度 = bat_htem - 40”，
 *   所以电池最高温这里减 40。
 * 输出固定 5 字节，例如：
 *   " 25C "、"125C "、"-05C "
 * 固定长度的好处是可以直接覆盖旧数字，减少残影和闪烁。
 */
void fmt_temp(byte raw, byte minus40)
{
  signed int t;

  t = (signed int)raw;
  if(minus40) t -= 40;

  if(t > 199) t = 199;
  if(t < -99) t = -99;

  if(t < 0)
  {
    t = -t;
    value_buf[0] = '-';
    value_buf[1] = (byte)(t / 10) + '0';
    value_buf[2] = (byte)(t % 10) + '0';
  }
  else if(t >= 100)
  {
    value_buf[0] = (byte)(t / 100) + '0';
    value_buf[1] = (byte)((t % 100) / 10) + '0';
    value_buf[2] = (byte)(t % 10) + '0';
  }
  else
  {
    value_buf[0] = ' ';
    value_buf[1] = (byte)(t / 10) + '0';
    value_buf[2] = (byte)(t % 10) + '0';
  }

  value_buf[3] = 'C';
  value_buf[4] = ' ';
}

/* 把 0~15 转成十六进制字符 '0'~'9'、'A'~'F' */
byte hex_digit(byte v)
{
  v &= 0x0F;
  if(v < 10) return (byte)(v + '0');
  return (byte)(v - 10 + 'A');
}

/*
 * 故障字格式化。
 * txt_fault_word 前 4 字节是中文“故障”，后 4 字节填十六进制故障码。
 * 例如 fault_word=0x1234，则显示“故障1234”。
 */
void fmt_fault(word fw)
{
  txt_fault_word[4] = hex_digit((byte)(fw >> 12));
  txt_fault_word[5] = hex_digit((byte)(fw >> 8));
  txt_fault_word[6] = hex_digit((byte)(fw >> 4));
  txt_fault_word[7] = hex_digit((byte)fw);
}

/* ============================ 串口发送函数 ============================ */

/* 兼容旧程序：把 sci_fs1 缓冲区前 xs_lenght 个字节发给迪文屏 */
void send1(byte xs_lenght)
{
  byte i;
  for(i=0;i<xs_lenght;i++) send1_sj(sci_fs1[i]);
}

/* SCI1 发送 1 字节到迪文屏 */
void send1_sj(byte fs_sj)
{
  while(!SCI1S1_TDRE){__RESET_WATCHDOG();}
  SCI1D = fs_sj;
  while(!SCI1S1_TC){__RESET_WATCHDOG();}
}

/*
 * 兼容旧 485 程序的发送函数。
 * 当前显示链路主要不使用 send2()，但保留避免以后要调试 485 时找不到。
 */
void send2(byte sj_lenght)
{
  byte i;
  PTED_PTED5 = 1;
  delay1(2);
  for(i=0;i<sj_lenght;i++) send2_sj(sci_fs[i]);
  delay1(2);
  PTED_PTED5 = 0;
}

/* SCI2 发送 1 字节，当前主要用于兼容旧程序 */
void send2_sj(byte fs_sj)
{
  while(!SCI2S1_TDRE){__RESET_WATCHDOG();}
  SCI2D = fs_sj;
  while(!SCI2S1_TC){__RESET_WATCHDOG();}
}

/* ============================ 简单延时函数 ============================ */

/* 较长软件延时，延时过程中持续喂狗 */
void delay(byte len)
{
  byte i,j,k;
  for(k=0;k<len;k++)
    for(i=0;i<255;i++)
      for(j=0;j<255;j++) __RESET_WATCHDOG();
}

/* 较短软件延时，主要用于连续发送迪文指令之间稍作间隔 */
void delay1(byte lcon)
{
  byte i,j;
  for(i=0;i<lcon;i++)
    for(j=0;j<50;j++) __RESET_WATCHDOG();
}

/* ============================ 中断函数 ============================ */

/*
 * RTC 定时中断。
 *
 * rtc_fp 每进一次中断加 1，累计到 3 次后置位 xs_bz，主循环刷新屏幕。
 * 这样即使主控数据没来，也会周期性重画数值，防止显示卡住。
 */
void interrupt Rtc()
{
  static byte rtc_fp = 0;
  rtc_fp++;
  if(rtc_fp == 3)
  {
    rtc_fp = 0;
    /* 不再周期性强制刷新，避免数值区域闪烁。
       收到主控新数据时，Sci2rx() 会置 xs_bz=1。 */
  }
  RTCSC |= 0x80;
}

/*
 * SCI2 接收中断：接收 64脚主控发来的 14 字节帧。
 *
 * 当前只解析 0x55 0x03 这一帧：
 *
 *   字节0  = 0x55      帧头
 *   字节1  = 0x03      帧类型：仪表/显示数据
 *   字节2  = speed     车速，按当前要求丢弃，不再作为显示模块
 *   字节3  = 小电池电压，0.1V 单位
 *   字节4  = 电池最高温度，显示为“电池最高温”
 *   字节5  = 总电流高字节，0.1A 单位，高字节先发
 *   字节6  = 总电流低字节
 *   字节7  = 行程高字节，单位 mm，高字节先发
 *   字节8  = 行程低字节
 *   字节9  = 保留，不再使用
 *   字节10 = 保留，不再使用
 *   字节11 = 故障/状态字高字节
 *   字节12 = 故障/状态字低字节
 *   字节13 = 前 13 字节异或校验
 *
 * 接收策略：
 *   cont_js 记录当前收到了第几个字节。
 *   第 0 字节必须是 0x55，否则丢弃重新等帧头。
 *   第 1 字节固定为 0x03；主控已删除旧车速和调试帧。
 *   收满 14 字节后再做异或校验；只有 0x03 帧会更新显示数据。
 */
void interrupt Sci2rx()
{
  /* cont_js：当前已接收的字节数；错误字节会清零并重新寻找 0x55。 */
  static byte cont_js=0;
  static byte js_bz=0;       /* 0xAA=帧格式仍有效，0=帧头或类型错误，停止接收本帧 */
  /* jy_jg：收满14字节后计算出的异或校验结果。 */
  static byte jy_jg=0;
  /* 只在上电收到第一帧后请求一次整屏补画，处理液晶上电较慢的情况。 */
  static byte startup_redraw_count=0;
  byte b;
  byte i;

  /* SCI2 接收主控的固定 14 字节显示帧：55 03 + 11 字节数据 + 异或校验。 */
  b=SCI2S1;
  sci_js[cont_js]=SCI2D;

  if(cont_js==0)
  {
    /* 0x55 是主控显示帧帧头；帧头正确才允许接收后续字节。 */
    if(sci_js[0]==0x55) js_bz=0xAA;
    else js_bz=0;
  }
  else if(cont_js==1)
  {
    /* 主控已经删除旧车速帧；小芯片只接收并显示 0x03 帧。 */
    /* 0x03 是当前仪表数据显示类型，其他类型不更新显示变量。 */
    if(sci_js[1]==0x03) js_bz=0xAA;
    else js_bz=0;
  }
  else js_bz=0xAA;  /* 帧头和类型已经确认，中间数据字节继续接收 */

  /* js_bz=0xAA 才推进接收计数，避免错位字节覆盖上一帧有效数据。 */
  if(js_bz==0xAA)
  {
    cont_js++;
    if(cont_js==14)
    {
      cont_js=0;
      jy_jg=0;
      for(i=0;i<13;i++) jy_jg^=sci_js[i];

      /* 异或校验正确才更新显示变量；校验失败时保留上一帧，避免半帧乱码。 */
      if(jy_jg==sci_js[13])
      {
        small_bat_tenth=sci_js[3];
        battery_high_temp=sci_js[4];
        total_current_da=((word)sci_js[5]<<8)|sci_js[6];
        line_disp_mm=((word)sci_js[7]<<8)|sci_js[8];
        /* byte9/byte10原为控制器和电机温度，当前协议保留位置但仪表不再使用。 */
        fault_word=((word)sci_js[11]<<8)|sci_js[12];

        /* 每收到新数据只通知数值刷新；标签不再随 100ms 数据帧反复补画。 */
        xs_bz=1;

        /* 第一帧后补画一次，处理液晶上电慢于小芯片的情况。 */
        if(startup_redraw_count<1)
        {
          startup_redraw_count++;
          if(lcd_full_redraw_pending<1) lcd_full_redraw_pending=1;
        }
      }
    }
  }
  else
  {
    /* 无效字节后重新寻找帧头。 */
    cont_js=0;
  }
}
