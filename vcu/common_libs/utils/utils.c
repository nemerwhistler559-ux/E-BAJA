/* utils.c —— [common_libs] 通用工具（对标 Purdue utils）：abs_sint 取绝对值
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

signed int abs_sint(signed int v)
{
	if(v < 0) return -v;
	return v;
}
