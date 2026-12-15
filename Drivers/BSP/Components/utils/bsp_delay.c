/* bsp_delay.c：基于 DWT 周期计数 */
#include "main.h"

static uint32_t fac_us = 0;

void delay_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    fac_us = SystemCoreClock / 1000000U;   /* H7 取 CPU 主频 */
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * fac_us;
    while ((DWT->CYCCNT - start) < ticks) { }
}

/* 按 1ms 分段, 避免 ms * 1000 在 32 位乘法中溢出 */
void delay_ms(uint32_t ms)
{
    uint32_t i;
    for (i = 0; i < ms; i++)
    {
        delay_us(1000);
    }
}