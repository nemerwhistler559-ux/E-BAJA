/* mid_fmt.h —— 数值格式化（显示字符串工具箱） */
#ifndef MID_FMT_H
#define MID_FMT_H

void fmt_travel(word mm);
void fmt_battery(byte tenth);
void fmt_current(word da);
void fmt_temp(byte raw, byte minus40);
byte hex_digit(byte v);
void fmt_fault(word fw);

#endif
