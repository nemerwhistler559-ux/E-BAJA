/* dearunits.h */
#ifndef DEARUNITS_H
#define DEARUNITS_H

signed int imu_raw_to_deg10(signed int raw);
word MID_CurrentAdcToDeciA(word cur_ad);
word MID_LineAdcToMm(word line_ad);

#endif /* DEARUNITS_H */
