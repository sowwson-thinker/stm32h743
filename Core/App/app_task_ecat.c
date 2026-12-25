#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "stdio.h"
#include "gpio.h"
/* ---- ?? SSC ???(????) ---- */
#include "ecat_def.h"
#include "ecatslv.h"        /* MainInit, nPdInputSize/nPdOutputSize */
#include "ecatappl.h"      /* MainLoop, bRunApplication */
#include "el9800hw.h"      /* HW_Init */
#include "GKG.h"    /* CiA402_Init, APPL_GenerateMapping */
#include "applInterface.h"   /* MainInit / MainLoop prototypes (SSC applInterface.h) */

/* ===== AL 状态监控：只在变化时打印一次，不刷屏 ===== */
static UINT16 s_lastAlStatus = 0xFFFF;
static UINT16 s_lastAlCode   = 0xFFFF;

static void EcatAlStatusLog(void)
{
    UINT16 alStatus = 0;
    UINT16 alCode   = 0;
    const char *stateStr;
    const char *codeStr = "";

    HW_EscReadWord(alStatus, 0x0130);   /* AL Status */
    HW_EscReadWord(alCode,   0x0134);   /* AL Status Code */

    if (alStatus == s_lastAlStatus && alCode == s_lastAlCode)
        return;                          /* 没变化不打印 */

    s_lastAlStatus = alStatus;
    s_lastAlCode   = alCode;

    switch (alStatus & 0x0F)
    {
    case 0x01: stateStr = "INIT";   break;
    case 0x02: stateStr = "PREOP";  break;
    case 0x04: stateStr = "SAFEOP"; break;
    case 0x08: stateStr = "OP";     break;
    default:   stateStr = "??";     break;
    }

    switch (alCode)
    {
    case 0x0000: codeStr = "no error";                 break;
    case 0x0016: codeStr = "invalid mbx cfg in PREOP"; break;
    case 0x001D: codeStr = "invalid SM OUT cfg";       break;
    case 0x001E: codeStr = "invalid SM IN cfg";        break;
    case 0x001B: codeStr = "sync watchdog";            break;
    case 0x002C: codeStr = "fatal sync error";         break;
    default:     codeStr = "see ETG.1000";             break;
    }

    printf("[ECAT] AL=0x%04X %s%s, code=0x%04X %s\r\n",
           alStatus,
           stateStr,
           (alStatus & 0x10) ? "+ERR" : "",     /* bit4 = 错误标志 */
           alCode,
           codeStr);
}

/**
 * ?? cia402appl.c ? main() ?????(USE_DEFAULT_MAIN=0 ??????):
 *   HW_Init(); MainInit(); CiA402_Init(); APPL_GenerateMapping(); for(;;) MainLoop();
 */
void StartEcatServiceTask(void *argument)
{
    (void)argument;

    HW_Init();                                      /* ESC ?? + SPI ?? + ??? + ? TIM2 */
    printf("[ECAT] HW_Init done\r\n");

    MainInit();                                     /* SSC ?????? */
    printf("[ECAT] MainInit done\r\n");

    APPL_GenerateMapping(&nPdInputSize, &nPdOutputSize);  /* PDO ?? */

    bRunApplication = TRUE;
    printf("[ECAT] yanxu SSC running, PDO in=%d out=%d\r\n",
           (int)nPdInputSize, (int)nPdOutputSize);

    for (;;)
    {
        PDOChannel0x7000.LED1 ? HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET):HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET); //LED1
        MainLoop();     /* ??/CoE/???????; PDO ? PDI ???? */
        EcatAlStatusLog();
        osDelay(1);
    }
}