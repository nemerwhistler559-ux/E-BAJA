/* main.c —— 入口：上电初始化（只跑一次）+ 调度循环入口
 * 架构（Phase-1.5）：components/<SWC>/（功能 SWC + 子模块） + scheduler/（调度） + common_libs/ + driver/ + hal/
 * main 只做两件事：Hal_* 初始化序列；for(;;) 调调度 App_Run()。
 */
#include <hidef.h>
#include "derivative.h"
#include "vcu_api.h"

void main(void)
{
    Hal_SystemInit();      /* 看门狗选项/时钟等待/各端口方向与初值 */

    Hal_Rtc_Init();        /* RTC 10ms 基础节拍 */
    Hal_Adc_Init();        /* ADC 通道/配置 */
    Hal_Sci1_Init();       /* SCI1 9600bps → 九轴 */
    Hal_Sci2_Init();       /* SCI2 9600bps → 仪表/无线 */
    delay(8);              /* 约 1s 上电等待 */

    Hal_Tpm1_Init();               /* TPM1 计数/模值 */
    pwm1_set_split_percent(0, 0);  /* 启动前写入 0% 安全比较值 */
    Hal_Tpm1_Start();              /* 开启两路低有效 PWM */

#if PWM_OUTPUT_SCAN_TEST_ONLY
    pwm_output_scan_test();        /* 独立 PWM 分档扫描测试 */
#endif

    CAN_init();            /* MSCAN 初始化 */
    EnableInterrupts;

    App_Init();

    for (;;)
    {
        App_Run();         /* 调度：SigPro → SafetyMonitor → CalMotTrq → Telem */
    }
}
