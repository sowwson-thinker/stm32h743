#include "app_io.h"
#include "main.h"

#define APP_KEY0_PIN KEY0_Pin
#define APP_LED0_PIN GPIO_PIN_1
#define APP_KEY_DEBOUNCE_MS 20U

static uint8_t s_keyCandidate;
static uint8_t s_keyStable;
static uint32_t s_keyCandidateSince;

void APP_IO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOB, APP_LED0_PIN, GPIO_PIN_SET);
    gpio.Pin = APP_LED0_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = APP_KEY0_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOH, &gpio);

    s_keyStable = (HAL_GPIO_ReadPin(GPIOH, APP_KEY0_PIN) == GPIO_PIN_RESET);
    s_keyCandidate = s_keyStable;
    s_keyCandidateSince = HAL_GetTick();
}

uint8_t APP_IO_ReadDigitalInputs(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = (HAL_GPIO_ReadPin(GPIOH, APP_KEY0_PIN) == GPIO_PIN_RESET);

    if (raw != s_keyCandidate)
    {
        s_keyCandidate = raw;
        s_keyCandidateSince = now;
    }

    if ((s_keyCandidate != s_keyStable) &&
        ((uint32_t)(now - s_keyCandidateSince) >= APP_KEY_DEBOUNCE_MS))
    {
        s_keyStable = s_keyCandidate;
    }

    return s_keyStable;
}

void APP_IO_WriteDigitalOutputs(uint8_t outputs)
{
    HAL_GPIO_WritePin(GPIOB, APP_LED0_PIN,
                      (outputs & 0x01U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
