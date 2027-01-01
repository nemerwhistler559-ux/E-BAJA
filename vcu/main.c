/* main.c —— 入口：板级初始化顺序 + 调度循环入口
 * 由现有 2025VCU_最终验证版.c 的 main()（384-612 行）拆出：
 * 初始化块按 HAL 层封装，主循环体移入 app_schedule.c，行为与顺序保持不变。
 */
#include <hidef.h>
#include "derivative.h"
#include "vcu_api.h"

void main(void)
{
    Hal_SystemInit();      /* 看门狗选项/时钟等待/各端口方向与初值（原 386-515 行） */

    Hal_Rtc_Init();        /* RTC 10ms 基础节拍（原 517-520 行） */
    Hal_Adc_Init();        /* ADC 通道/配置（原 522-529 行） */
    Hal_Sci1_Init();       /* SCI1 9600bps → 九轴（原 531-536 行） */
    Hal_Sci2_Init();       /* SCI2 9600bps → 仪表/无线（原 538-543 行） */
    delay(8);              /* 约 1s 上电等待（原 546 行） */

    Hal_Tpm1_Init();               /* TPM1 计数/模值（原 550-561 行） */
    pwm1_set_split_percent(0, 0);  /* 启动前写入 0% 安全比较值（原 562 行） */
    Hal_Tpm1_Start();              /* 开启两路低有效 PWM（原 563-565 行） */

#if PWM_OUTPUT_SCAN_TEST_ONLY
    pwm_output_scan_test();        /* 独立 PWM 分档扫描测试（原 567-570 行） */
#endif

    CAN_init();            /* MSCAN 初始化（原 573 行） */
    EnableInterrupts;

    for (;;)
    {
        App_Schedule_Run();    /* 原主循环体（586-611 行）：喂狗 + 7 个步骤 */
    }
}
