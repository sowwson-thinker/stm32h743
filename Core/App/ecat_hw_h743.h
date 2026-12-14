#ifndef __ECAT_HW_H743_H
#define __ECAT_HW_H743_H

#include "stm32h7xx_hal.h"
#include "spi.h"        /* hspi1 */
#include "tim.h"        /* htim2 */

/*---------------- ESC SPI ??: CS = PA4 ----------------*/
#define SELECT_SPI      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET)
#define DESELECT_SPI    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET)

/*---------------- ???? ----------------*/
uint8_t WR_CMD(uint8_t cmd);        /* SPI ?????(??),???? SPL ?      */
void    ecat_hw_esc_reset(void);    /* RESET=PA12 ???? ET1100 ?????     */
void    ecat_irq_enable(void);      /* ? EXTI15_10 NVIC (IRQ+SYNC0+SYNC1 ??)  */
void    ecat_timer_start(void);     /* ?? TIM2 1ms ????                    */

#endif