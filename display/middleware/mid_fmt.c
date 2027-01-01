/* mid_fmt.c —— 数值格式化：行程(cm)/小电池(V)/总电流(A)/温度(℃)/故障码(hex) → value_buf
 * 由现有 yb26BAHA（32脚仪表转发程序，已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：中间件层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../display_api.h"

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

byte hex_digit(byte v)
{
  v &= 0x0F;
  if(v < 10) return (byte)(v + '0');
  return (byte)(v - 10 + 'A');
}

void fmt_fault(word fw)
{
  txt_fault_word[4] = hex_digit((byte)(fw >> 12));
  txt_fault_word[5] = hex_digit((byte)(fw >> 8));
  txt_fault_word[6] = hex_digit((byte)(fw >> 4));
  txt_fault_word[7] = hex_digit((byte)fw);
}
