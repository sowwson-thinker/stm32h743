/* bsp_delay.h：基于 DWT 周期计数的延时接口 */
#ifndef __BSP_DELAY_H
#define __BSP_DELAY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化 DWT 周期计数器，需在时钟树配置完成后调用 */
void delay_init(void);

/* 忙等微秒级延时，依赖 CPU 主频，单次不宜超过约 10s（32 位计数器回绕） */
void delay_us(uint32_t us);

/* 忙等毫秒级延时, 内部按 1ms 分段调用 delay_us */
void delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_DELAY_H */
