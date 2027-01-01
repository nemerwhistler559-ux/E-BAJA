/* dash_frame.c —— [Telem] 0x03 仪表帧组包子模块：16 字节 + XOR 校验填入 sci_fs（原 send_display_100ms 的组包段）
 * E-BAJA vcu Phase-1.5
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void DashFrame_Build(void)
{
  byte i;

  sci_fs[0]=0x55;
  sci_fs[1]=0x03;
  sci_fs[2]=vol_jg;            /* 小电池电压，单位0.1V。 */
  sci_fs[3]=(byte)(bms_current_da>>8);
  sci_fs[4]=(byte)(bms_current_da&0x00FF);

#if LINE_COMM_TEST
  /* 通讯测试时覆盖行程值；正常使用时LINE_COMM_TEST必须为0。 */
  {
    static word test_line_mm=0;
    static byte test_line_dir=0;

    if(test_line_dir==0)
    {
      if(test_line_mm<line_max_mm)
        test_line_mm+=10;
      else
        test_line_dir=1;
    }
    else
    {
      if(test_line_mm>0)
        test_line_mm-=10;
      else
        test_line_dir=0;
    }
    line_disp_mm=test_line_mm;
  }
#endif

  sci_fs[5]=(byte)(line_disp_mm>>8);
  sci_fs[6]=(byte)(line_disp_mm&0x00FF);
  sci_fs[7]=(byte)(bms_soc_tenth>>8);
  sci_fs[8]=(byte)(bms_soc_tenth&0x00FF);
  fill_display_fault_code();

  /* byte13~14新增动力电池总电压，单位0.1V；原有字段位置保持不变。 */
  sci_fs[13]=(byte)(bms_voltage_dv>>8);
  sci_fs[14]=(byte)(bms_voltage_dv&0x00FF);

  sci_fs[15]=0;
  for(i=0;i<15;i++)
    sci_fs[15]^=sci_fs[i];
}
