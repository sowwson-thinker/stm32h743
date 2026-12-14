#include "cmsis_os2.h"
#include "main.h"
#include "gpio.h"
#include "ecat_def.h"
#include "ecatslv.h"        /* nAlStatus, STATE_OP, STATE_SAFEOP */

/* ????? LED:??? */
#define LED_RUN_PORT    GPIOB
#define LED_RUN_PIN     GPIO_PIN_1     /* PB1: ???? */
#define LED_ECAT_PORT   GPIOB
#define LED_ECAT_PIN    GPIO_PIN_0     /* PB0: EtherCAT ?? */
#define LED_ON          GPIO_PIN_RESET
#define LED_OFF         GPIO_PIN_SET

void StartHealthTask(void *argument)
{
    (void)argument;
    uint8_t hb = 0;

    for (;;)
    {
        /* ---- PB1 ??:5 x 100ms = 500ms ?? ---- */
        if (++hb >= 5)
        {
            hb = 0;
            //HAL_GPIO_TogglePin(LED_RUN_PORT, LED_RUN_PIN);
        }

        /* ---- PB0 EtherCAT ??? ----
           nAlStatus: ?4?? AL ??(1=INIT 2=PREOP 4=SAFEOP 8=OP), bit4 ????? */
        switch (nAlStatus & 0x0F)
        {
        case STATE_OP:
            HAL_GPIO_WritePin(LED_ECAT_PORT, LED_ECAT_PIN, LED_ON);   /* OP: ?? */
            break;
        case STATE_SAFEOP:
            HAL_GPIO_TogglePin(LED_ECAT_PORT, LED_ECAT_PIN);          /* SAFEOP: ?? */
            break;
        default:
            HAL_GPIO_WritePin(LED_ECAT_PORT, LED_ECAT_PIN, LED_OFF);  /* INIT/PREOP: ? */
            break;
        }

        osDelay(100);
    }
}