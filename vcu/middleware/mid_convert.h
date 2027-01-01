/* mid_convert.h —— 工程量换算工具箱 */
#ifndef MID_CONVERT_H
#define MID_CONVERT_H

byte battery_trf(word vol_cs);
signed int imu_raw_to_deg10(signed int raw);
signed int abs_sint(signed int v);
word MID_CurrentAdcToDeciA(word cur_ad);
word MID_LineAdcToMm(word line_ad);

#endif
