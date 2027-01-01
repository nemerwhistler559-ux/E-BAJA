/* mid_filter.c —— 中值平均滤波 filtering() + 1/4 递推平均 MID_FilterQuarter()
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：中间件层
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

//------滤波函数----//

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

/* MID_FilterQuarter —— 1/4 递推平均滤波（原 sample_adc_inputs 内联逻辑迁出）
 * *average==0 时用新值初始化初值，否则 avg=(avg*3+new)>>2。返回滤波后的值。 */
word MID_FilterQuarter(word *average, word new_value)
{
  if(*average==0)
    *average=new_value;
  else
    *average=(word)((*average*3+new_value)>>2);
  return *average;
}
