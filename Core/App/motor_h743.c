#include "motor_h743.h"
#include "tim.h"     /* htim4 */

/* TIM4 ???? = 1MHz(CubeMX ? PSC=149)?
   ?? F405 ? 84MHz ???ARR=84000000/??;
   ??????? shim ????,????????:freq_hz = ?????? */
#define MOTOR_TIM_CLK_HZ   1000000U

#define MOTOR_ENA_PIN      GPIO_PIN_3    /* PD3 */
#define MOTOR_DIR_PIN      GPIO_PIN_6    /* PD6 */

void motor_init(void)
{
    HAL_GPIO_WritePin(GPIOD, MOTOR_ENA_PIN, GPIO_PIN_RESET);  /* ENA 3¡¤¨º1?¨¹ */
    HAL_GPIO_WritePin(GPIOD, MOTOR_DIR_PIN, GPIO_PIN_RESET);  /* DIR ?y¡Áa   */
}

void motor_enable(uint8_t en)
{
    HAL_GPIO_WritePin(GPIOD, MOTOR_ENA_PIN, en ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void motor_dir(uint8_t reverse)
{
    HAL_GPIO_WritePin(GPIOD, MOTOR_DIR_PIN, reverse ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void motor_set_pulse_freq(uint32_t freq_hz)
{
    uint32_t arr;

    if (freq_hz == 0U) { motor_stop(); return; }
    if (freq_hz > 100000U) freq_hz = 100000U;   /* ???? 100kHz */

    arr = MOTOR_TIM_CLK_HZ / freq_hz;
    if (arr < 2U) arr = 2U;

    __HAL_TIM_SET_AUTORELOAD(&htim4, arr - 1U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, arr / 2U);  /* 50% ??? */
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
}

void motor_stop(void)
{
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
}