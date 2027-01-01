/* lerp_lut.c —— [common_libs] 查表线性插值（对标 Purdue lerp_lut）：小电池 AD → 0.1V 电压查表换算（原 battery_trf）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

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
