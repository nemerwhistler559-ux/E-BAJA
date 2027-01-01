/* filter.c —— [common_libs] 滤波：4 采样中值平均 filtering() + 1/4 递推平均 MID_FilterQuarter()
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

word filtering(void)
{	 
	 byte i,j;
	 word temp;
	 
	 for(i=0;i<3;++i)
		 for(j=0;j<3-i;++j)
			if(zhad_sju[j]>zhad_sju[j+1]) 
			{
			 temp=zhad_sju[j];			 
			 zhad_sju[j]=zhad_sju[j+1];
			 zhad_sju[j+1]=temp;
			}
			temp=(zhad_sju[1]+zhad_sju[2])/2;
			return temp;		 
}

word MID_FilterQuarter(word *average, word new_value)
{
  if(*average==0)
    *average=new_value;
  else
    *average=(word)((*average*3+new_value)>>2);
  return *average;
}
