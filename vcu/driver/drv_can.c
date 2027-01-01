/* drv_can.c —— MSCAN 接收中断：BMS 0x1E1/0x1E2 与两路油门编码器帧（【Phase-2 待办】解析下沉中间件 mid_proto）
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：驱动层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

void interrupt Canrx()
{
  byte i;                 /* 循环计数器：依次读取 CAN 数据区的 8 个字节。 */
  byte hit;               /* MSCAN 命中的接收滤波器序号：0~3。 */
  word can_id;            /* 当前标准帧11位ID，由标识寄存器重新组合得到。 */
  word raw;               /* BMS 16位原始信号临时值。 */
  signed long current_tmp; /* 电流换算使用32位临时量，避免16位减法下溢。 */

  /* 把 MSCAN 接收缓冲区 CANRDSR0~CANRDSR7 复制到普通数组，后续按协议字段解析。 */
  for(i=0;i<8;i++) rx_data[i]=*(&CANRDSR0+i);

  hit=CANIDAC & 0x07;     /* 滤波器1接收BMS，滤波器2/3接收左右油门编码器。 */
  can_id=((word)CANRIDR0<<3)|((word)CANRIDR1>>5);

  if(hit==1)
  {
    /* BMS信息1：0x1E1，8字节，16位字段按高字节在前解析。 */
    if(can_id==0x1E1 && CANRDLR>=8)
    {
      raw=((word)rx_data[0]<<8)|rx_data[1];
      bms_voltage_dv=raw;

      raw=((word)rx_data[2]<<8)|rx_data[3];
      /* 协议表定义为有符号16位、0.1A分辨率、偏移0；直接按二补码解释。 */
      current_tmp=(signed long)((signed int)raw);
      if(current_tmp>10000L) current_tmp=10000L;
      if(current_tmp<-10000L) current_tmp=-10000L;
      bms_current_da=(signed int)current_tmp;

      raw=((word)rx_data[4]<<8)|rx_data[5];
      bms_soc_tenth=raw;
      if(bms_soc_tenth>1000) bms_soc_tenth=1000;

      bms_alarm_code=((word)rx_data[6]<<8)|rx_data[7];
      bms_data_age=0;
    }
    /* BMS信息2：0x1E2，保存充电请求和当前充放电状态。 */
    else if(can_id==0x1E2 && CANRDLR>=2)
    {
      bms_charging_request=rx_data[0];
      bms_status=rx_data[1];
      /* 状态帧单独刷新0x1E2计时，不替代电压/SOC数据计时。 */
      bms_status_age=0;
    }
  }
  else if(hit==2)
  {
    /*
     * ID1油门编码器返回7字节：07 01 01 ValueL Value1 Value2 ValueH。
     * 旧程序把所有DLC小于8的帧提前丢弃，导致油门永远保持零输出；这里按协议接受7字节帧。
     */
    if(CANRDLR>=7 && rx_data[0]>=7 && rx_data[1]==0x01 && rx_data[2]==0x01)
    {
      ar_data=(ulong)rx_data[3]+(ulong)rx_data[4]*256UL+(ulong)rx_data[5]*65536UL+(ulong)rx_data[6]*16777216UL;
      ar_can_age=0;
    }
  }
  else if(hit==3)
  {
    /* ID2油门编码器使用相同7字节格式，仅设备地址变为0x02。 */
    if(CANRDLR>=7 && rx_data[0]>=7 && rx_data[1]==0x02 && rx_data[2]==0x01)
    {
      al_data=(ulong)rx_data[3]+(ulong)rx_data[4]*256UL+(ulong)rx_data[5]*65536UL+(ulong)rx_data[6]*16777216UL;
      al_can_age=0;
    }
  }

  CANRFLG_RXF=1;          /* 所有分支结束后释放接收缓冲区。 */
}
