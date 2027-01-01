/* mid_convert.c —— 换算工具箱：小电池电压查表 battery_trf / 九轴角度 / 电流与线位移换算 / abs_sint
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：中间件层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

signed int abs_sint(signed int v)
{
	if(v < 0) return -v;
	return v;
}

/*
 * imu_raw_to_deg10()
 *
 * 作用：把九轴角度原始值转换成 0.1° 单位。
 *
 * 文档公式：
 *      角度 = raw / 32768 * 180°
 *
 * 为了不用浮点数，程序把角度扩大10倍保存：
 *      角度x10 = raw / 32768 * 180 * 10
 *              = raw * 1800 / 32768
 *              = raw * 225 / 4096
 *
 * 例子：
 *      返回值 25  表示  2.5°
 *      返回值 -40 表示 -4.0°
 */
signed int imu_raw_to_deg10(signed int raw)
{
	return (signed int)(((long)raw * 225L) / 4096L);
}

/*--- 小电池电压转换函数 ---*/
byte battery_trf(word vol_cs)        
{
  byte i,vol_jg;
  word vol_zh;
  
  if(vol_cs<=vol_ad[0])
	  vol_jg = 90;  
  
  else if(vol_cs>vol_ad[7])
	  vol_jg = 160;
  
  else 
  { 
    for(i=0;i<7;i++)      
     if((vol_cs>vol_ad[i])&&(vol_cs<=vol_ad[i+1])) 
     {      
    	 vol_zh = 10*(vol_cs-vol_ad[i])/(vol_ad[i+1]-vol_ad[i])+10*i+90;
      break;          //退出全部循环, 执行下一条语句
     }     
    vol_jg = (unsigned char)vol_zh;       //制数据转换：在数据类型后不加*
  }
 return vol_jg;
}

/* MID_CurrentAdcToDeciA —— 霍尔总电流 AD 值 → 0.1A 单位（原 sample_adc_inputs 内联逻辑迁出）
 * 4~20mA 对应 0~200A：<=cur_ad_offset 为 0，>=cur_ad_offset+cur_ad_span 饱和 2000。 */
word MID_CurrentAdcToDeciA(word cur_ad)
{
  if(cur_ad<=cur_ad_offset)
    return 0;
  if(cur_ad>=cur_ad_offset+cur_ad_span)
    return 2000;
  return (word)((ulong)(cur_ad-cur_ad_offset)*2000/cur_ad_span);
}

/* MID_LineAdcToMm —— 线位移 AD 值 → mm（原 sample_adc_inputs 内联逻辑迁出）
 * ad_offset~ad_offset+ad_span 映射 0~line_max_mm（当前为复用 AD5 的测试通路）。 */
word MID_LineAdcToMm(word line_ad)
{
  if(line_ad<=ad_offset)
    return 0;
  if(line_ad>=ad_offset+ad_span)
    return line_max_mm;
  return (word)((ulong)(line_ad-ad_offset)*line_max_mm/ad_span);
}
