/* dearunits.c —— [common_libs] 工程量换算（对标 Purdue dearunits）：九轴原始值→0.1°、电流 AD→0.1A、线位移 AD→mm
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

signed int imu_raw_to_deg10(signed int raw)
{
	return (signed int)(((long)raw * 225L) / 4096L);
}

word MID_CurrentAdcToDeciA(word cur_ad)
{
  if(cur_ad<=cur_ad_offset)
    return 0;
  if(cur_ad>=cur_ad_offset+cur_ad_span)
    return 2000;
  return (word)((ulong)(cur_ad-cur_ad_offset)*2000/cur_ad_span);
}

word MID_LineAdcToMm(word line_ad)
{
  if(line_ad<=ad_offset)
    return 0;
  if(line_ad>=ad_offset+ad_span)
    return line_max_mm;
  return (word)((ulong)(line_ad-ad_offset)*line_max_mm/ad_span);
}
