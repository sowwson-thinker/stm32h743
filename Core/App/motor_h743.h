#ifndef __MOTOR_H743_H
#define __MOTOR_H743_H

#include "stm32h7xx_hal.h"

void motor_init(void);                        /* ENA=?(???), DIR=?, PWM ??   */
void motor_enable(uint8_t en);                /* 1=??(PD13 ?)  0=???          */
void motor_dir(uint8_t reverse);              /* 0=??(PD14 ?)  1=??(PD14 ?)   */
void motor_set_pulse_freq(uint32_t freq_hz);  /* ????????? TIM4 PWM        */
void motor_stop(void);                        /* ????                           */

#endif