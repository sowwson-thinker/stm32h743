//############################################################
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//版权所有，盗版必究
//EtherCAT学习板
//Author：南京研旭
//店铺: http://yanxusmpj.tmall.com/index.htm
//############################################################
//############################################################
//  H743 移植版（HAL 库）—— 按《研旭SSC移植施工方案_v3》第七节修改
//  改动点：include、中断宏组、定时器宏组、HW_Init、合并 EXTI15_10 ISR、删 GPIO_Config
//############################################################
/**
\addtogroup EL9800_HW EL9800 Platform (Serial ESC Access)
@{
*/

/**
\file    el9800hw.c
\author EthercatSSC@beckhoff.com
\brief Implementation
Hardware access implementation for EL9800 onboard PIC18/PIC24 connected via SPI to ESC

\version 5.11
*/

/*--------------------------------------------------------------------------------------
------
------    Includes
------
--------------------------------------------------------------------------------------*/
#include "ecat_def.h"
#if EL9800_HW
#include "ecat_hw_h743.h"     /* H743: 替代 SPI1.h —— SELECT_SPI/DESELECT_SPI/WR_CMD */
#include "motor_h743.h"       /* H743: 电机 shim */
#include "ecatslv.h"

#define    _EL9800HW_ 1
#include "el9800hw.h"
#undef    _EL9800HW_

#include "ecatappl.h"

/*--------------------------------------------------------------------------------------
------
------    internal Types and Defines
------
--------------------------------------------------------------------------------------*/

typedef union
{
    unsigned short    Word;
    unsigned char    Byte[2];
} UBYTETOWORD;

typedef union
{
    UINT8           Byte[2];
    UINT16          Word;
}
UALEVENT;

/*-----------------------------------------------------------------------------------------
------
------    SPI defines/macros
------
-----------------------------------------------------------------------------------------*/
#define SPI_DEACTIVE                    1
#define SPI_ACTIVE                        0

#if INTERRUPTS_SUPPORTED
/*-----------------------------------------------------------------------------------------
------
------    Global Interrupt setting
------
-----------------------------------------------------------------------------------------*/

#define DISABLE_GLOBAL_INT                 __disable_irq()   /* 保留: 仅 HW_Init 末尾用一次 */
#define ENABLE_GLOBAL_INT                  __enable_irq()
#define    DISABLE_AL_EVENT_INT           HAL_NVIC_DisableIRQ(EXTI15_10_IRQn)  /* H743: 只屏蔽 ESC 中断, 不动全局 */
#define    ENABLE_AL_EVENT_INT            HAL_NVIC_EnableIRQ(EXTI15_10_IRQn)

/*-----------------------------------------------------------------------------------------
------
------    ESC Interrupt  (H743: PA11 = EXTI 线11, 向量 EXTI15_10_IRQHandler)
------
-----------------------------------------------------------------------------------------*/
#if AL_EVENT_ENABLED
#define    INIT_ESC_INT           ecat_irq_enable();        /* GPIO/EXTI 线由 CubeMX 配好, 这里开 NVIC */
#define    EcatIsr                EXTI15_10_IRQHandler      /* H7 上 PA11 也是这个向量名, 不变 */
#define    ACK_ESC_INT            __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_11);

#endif //#if AL_EVENT_ENABLED

/*-----------------------------------------------------------------------------------------
------
------    SYNC0/SYNC1 Interrupt  (H743: PB10=EXTI10, PB14=EXTI14, 与 PA11 共享 EXTI15_10 向量)
------
-----------------------------------------------------------------------------------------*/
#if DC_SUPPORTED && _STM32_IO8
#define    INIT_SYNC0_INT                  /* CubeMX 已配置 PB10, NVIC 随 IRQ 一起开 */
#define    INIT_SYNC1_INT                  /* CubeMX 已配置 PB14 */
#define    DISABLE_SYNC0_INT               /* 共享向量不单独关, 保持空 */
#define    ENABLE_SYNC0_INT
#define    DISABLE_SYNC1_INT
#define    ENABLE_SYNC1_INT
#define    ACK_SYNC0_INT                   __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_10);
#define    ACK_SYNC1_INT                   __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_14);

/* H743: 三线共享一个向量, Sync0Isr/Sync1Isr 不再映射到中断向量名,
   改成普通函数名, 由合并后的 EcatIsr 按挂起位分发调用 */
#define    Sync0Isr                        Sync0Isr_H743
#define    Sync1Isr                        Sync1Isr_H743

#endif //#if DC_SUPPORTED && _STM32_IO8

#endif	//#if INTERRUPTS_SUPPORTED
/*-----------------------------------------------------------------------------------------
------
------    Hardware timer  (H743: TIM2, 1MHz 计数, 1ms 更新中断)
------
-----------------------------------------------------------------------------------------*/
#if _STM32_IO8
#if ECAT_TIMER_INT
#define ECAT_TIMER_INT_STATE
#define ECAT_TIMER_ACK_INT                __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
#define    TimerIsr                     TIM2_IRQHandler               /* 不变! 向量名相同 */
#define    ENABLE_ECAT_TIMER_INT        HAL_NVIC_EnableIRQ(TIM2_IRQn) ;
#define    DISABLE_ECAT_TIMER_INT       HAL_NVIC_DisableIRQ(TIM2_IRQn) ;

#define INIT_ECAT_TIMER            ecat_timer_start() ;    /* CubeMX 已配时基, 这里启动 */

#define STOP_ECAT_TIMER            DISABLE_ECAT_TIMER_INT;/*disable timer interrupt*/ \

#define START_ECAT_TIMER          ENABLE_ECAT_TIMER_INT


#else    //#if ECAT_TIMER_INT

#define INIT_ECAT_TIMER                   ecat_timer_start()

#define STOP_ECAT_TIMER              HAL_TIM_Base_Stop(&htim2);

#define START_ECAT_TIMER              HAL_TIM_Base_Start(&htim2);

#endif //#else #if ECAT_TIMER_INT

#elif _STM32_IO4

#if !ECAT_TIMER_INT
#define    ENABLE_ECAT_TIMER_INT       HAL_NVIC_EnableIRQ(TIM2_IRQn) ;
#define    DISABLE_ECAT_TIMER_INT      HAL_NVIC_DisableIRQ(TIM2_IRQn) ;
#define INIT_ECAT_TIMER               ecat_timer_start() ;
#define STOP_ECAT_TIMER               HAL_TIM_Base_Stop(&htim2);
#define START_ECAT_TIMER              HAL_TIM_Base_Start(&htim2);

#else    //#if !ECAT_TIMER_INT

#warning "define Timer Interrupt Macros"

#endif //#else #if !ECAT_TIMER_INT
#endif //#elif _STM32_IO4

/*-----------------------------------------------------------------------------------------
------
------    Configuration Bits
------
-----------------------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------------------
------
------    LED defines
------
-----------------------------------------------------------------------------------------*/
#if _STM32_IO8
// EtherCAT Status LEDs -> StateMachine
#define LED_ECATGREEN
#define LED_ECATRED
#endif //_STM32_IO8


/*--------------------------------------------------------------------------------------
------
------    internal Variables
------
--------------------------------------------------------------------------------------*/
UALEVENT         EscALEvent;            //contains the content of the ALEvent register (0x220), this variable is updated on each Access to the Esc

/*--------------------------------------------------------------------------------------
------
------    internal functions
------
--------------------------------------------------------------------------------------*/


/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief  The function operates a SPI access without addressing.

        The first two bytes of an access to the EtherCAT ASIC always deliver the AL_Event register (0x220).
        It will be saved in the global "EscALEvent"
*////////////////////////////////////////////////////////////////////////////////////////
static void GetInterruptRegister(void)
{

    #if AL_EVENT_ENABLED
    DISABLE_AL_EVENT_INT;
#endif

    /* select the SPI */
    SELECT_SPI;

     HW_EscReadIsr((MEM_ADDR *)&EscALEvent.Word, 0x220, 2);
    /* if the SPI transmission rate is higher than 15 MBaud, the Busy detection shall be
       done here */

  DESELECT_SPI;
 #if AL_EVENT_ENABLED
    ENABLE_AL_EVENT_INT;
#endif
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief  The function operates a SPI access without addressing.
        Shall be implemented if interrupts are supported else this function is equal to "GetInterruptRegsiter()"

        The first two bytes of an access to the EtherCAT ASIC always deliver the AL_Event register (0x220).
        It will be saved in the global "EscALEvent"
*////////////////////////////////////////////////////////////////////////////////////////
#if !INTERRUPTS_SUPPORTED
#define ISR_GetInterruptRegister GetInterruptRegister
#else
static void ISR_GetInterruptRegister(void)
{
    /* SPI should be deactivated to interrupt a possible transmission */
    DESELECT_SPI;

    /* select the SPI */
    SELECT_SPI;

         HW_EscReadIsr((MEM_ADDR *)&EscALEvent.Word, 0x220, 2);

  /* if the SPI transmission rate is higher than 15 MBaud, the Busy detection shall be
       done here */

    DESELECT_SPI;
}
#endif //#else #if !INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief The function addresses the EtherCAT ASIC via SPI for a following SPI access.
*////////////////////////////////////////////////////////////////////////////////////////
static void AddressingEsc( UINT16 Address, UINT8 Command )
{
    UBYTETOWORD tmp;
    VARVOLATILE UINT8 dummy;
    tmp.Word = ( Address << 3 ) | Command;
    /* select the SPI */
    SELECT_SPI;


   /* there have to be at least 15 ns after the SPI1_SEL signal was active (0) before
       the transmission shall be started */
    /* send the first address/command byte to the ESC */

        dummy =     WR_CMD(tmp.Byte[1]);

    /* send the second address/command byte to the ESC */

        dummy =     WR_CMD(tmp.Byte[0]);

    /* if the SPI transmission rate is higher than 15 MBaud, the Busy detection shall be
       done here */
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Command    ESC_WR performs a write access; ESC_RD performs a read access.

 \brief The function addresses the EtherCAT ASIC via SPI for a following SPI access.
        Shall be implemented if interrupts are supported else this function is equal to "AddressingEsc()"
*////////////////////////////////////////////////////////////////////////////////////////

#if !INTERRUPTS_SUPPORTED
#define ISR_AddressingEsc AddressingEsc
#else
static void ISR_AddressingEsc( UINT16 Address, UINT8 Command )
{
    VARVOLATILE UINT8 dummy;
    UBYTETOWORD tmp;
    tmp.Word = ( Address << 3 ) | Command;

    /* select the SPI */
    SELECT_SPI;

    /* there have to be at least 15 ns after the SPI1_SEL signal was active (0) before
      the transmission shall be started */

    /* send the first address/command byte to the ESC */
        dummy= WR_CMD(tmp.Byte[1]);

   /* send the second address/command byte to the ESC */

        dummy= WR_CMD(tmp.Byte[0]);
    /* if the SPI transmission rate is higher than 15 MBaud, the Busy detection shall be
       done here */
}
#endif //#else #if !INTERRUPTS_SUPPORTED
/*--------------------------------------------------------------------------------------
------
------    exported hardware access functions
------
--------------------------------------------------------------------------------------*/

/* H743: 研旭原版的 GPIO_Config()（SPL 的 LED/按键配置）整段删除——没人调用 */

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0 if initialization was successful

 \brief    This function intialize the Process Data Interface (PDI) and the host controller.
*////////////////////////////////////////////////////////////////////////////////////////
UINT8 HW_Init(void)
{
    UINT16 intMask;

    ecat_hw_esc_reset();          /* H743: 替代 SPI1_GPIO_Init(): SPI 口 CubeMX 已配, 这里做 ESC 复位握手 */
    motor_init();                 /* H743: 替代 Motor_Init()+GPIO_SetBits(ENA): ENA 默认撤使能 */

    /* ↓↓↓ SPI 通信自测(写0x93回读)原样保留 ↓↓↓ */
    do
    {
        intMask = 0x93;
        HW_EscWriteWord(intMask, ESC_AL_EVENTMASK_OFFSET);
        intMask = 0;
        HW_EscReadWord(intMask, ESC_AL_EVENTMASK_OFFSET);
    } while (intMask != 0x93);

    intMask = 0x00;

    HW_EscWriteDWord(intMask, ESC_AL_EVENTMASK_OFFSET);
    /* ↑↑↑ 原样保留 ↑↑↑ */

#if AL_EVENT_ENABLED
    INIT_ESC_INT;
    ENABLE_ESC_INT();
#endif

#if DC_SUPPORTED&& _STM32_IO8
    INIT_SYNC0_INT
    INIT_SYNC1_INT

    ENABLE_SYNC0_INT;
    ENABLE_SYNC1_INT;
#endif

    INIT_ECAT_TIMER;
    START_ECAT_TIMER;

#if INTERRUPTS_SUPPORTED
    /* enable all interrupts */
    ENABLE_GLOBAL_INT;
#endif

    return 0;
}



/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    This function shall be implemented if hardware resources need to be release
        when the sample application stops
*////////////////////////////////////////////////////////////////////////////////////////
void HW_Release(void)
{

}

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    first two Bytes of ALEvent register (0x220)

 \brief  This function gets the current content of ALEvent register
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 HW_GetALEventRegister(void)
{
    GetInterruptRegister();
    return EscALEvent.Word;
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    first two Bytes of ALEvent register (0x220)

 \brief  The SPI PDI requires an extra ESC read access functions from interrupts service routines.
        The behaviour is equal to "HW_GetALEventRegister()"
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 HW_GetALEventRegister_Isr(void)
{
     ISR_GetInterruptRegister();
    return EscALEvent.Word;
}
#endif


#if UC_SET_ECAT_LED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param RunLed            desired EtherCAT Run led state
 \param ErrLed            desired EtherCAT Error led state

  \brief    This function updates the EtherCAT run and error led
*////////////////////////////////////////////////////////////////////////////////////////
void HW_SetLed(UINT8 RunLed,UINT8 ErrLed)
{
#if _STM32_IO8
 //     LED_ECATGREEN = RunLed;
//      LED_ECATRED   = ErrLed;
#endif
}
#endif //#if UC_SET_ECAT_LED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves read data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

 \brief  This function operates the SPI read access to the EtherCAT ASIC.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscRead( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{
    /* HBu 24.01.06: if the SPI will be read by an interrupt routine too the
                     mailbox reading may be interrupted but an interrupted
                     reading will remain in a SPI transmission fault that will
                     reset the internal Sync Manager status. Therefore the reading
                     will be divided in 1-byte reads with disabled interrupt */
    UINT16 i = Len;
    UINT8 *pTmpData = (UINT8 *)pData;

    /* loop for all bytes to be read */
    while ( i-- > 0 )
    {
        #if AL_EVENT_ENABLED
        /* the reading of data from the ESC can be interrupted by the
           AL Event ISR, in that case the address has to be reinitialized,
           in that case the status flag will indicate an error because
           the reading operation was interrupted without setting the last
           sent byte to 0xFF */
        DISABLE_AL_EVENT_INT;
#endif
         AddressingEsc( Address, ESC_RD );

        /* when reading the last byte the DI pin shall be 1 */
        *pTmpData++= WR_CMD(0xFF);

        /* there has to be at least 15 ns + CLK/2 after the transmission is finished
           before the SPI1_SEL signal shall be 1 */
        DESELECT_SPI;//fix int
        /* enable the ESC interrupt to get the AL Event ISR the chance to interrupt,
           if the next byte is the last the transmission shall not be interrupted,
           otherwise a sync manager could unlock the buffer, because the last was
           read internally */
        #if AL_EVENT_ENABLED
        ENABLE_AL_EVENT_INT;
#endif

        /* next address */
        Address++;
    }
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves read data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

\brief  The SPI PDI requires an extra ESC read access functions from interrupts service routines.
        The behaviour is equal to "HW_EscRead()"
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscReadIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{
    UINT16 i = Len;
    UINT8 data = 0;

   UINT8 *pTmpData = (UINT8 *)pData;

    /* send the address and command to the ESC */
     ISR_AddressingEsc( Address, ESC_RD );
    /* loop for all bytes to be read */
    while ( i-- > 0 )
    {
        if ( i == 0 )
        {
            /* when reading the last byte the DI pin shall be 1 */
            data = 0xFF;
        }

        *pTmpData++= WR_CMD(data);
    }

    /* there has to be at least 15 ns + CLK/2 after the transmission is finished
       before the SPI1_SEL signal shall be 1 */
    DESELECT_SPI;
}
#endif //#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves write data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

  \brief  This function operates the SPI write access to the EtherCAT ASIC.
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscWrite( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{
    UINT16 i = Len;
    VARVOLATILE UINT8 dummy;

    UINT8 *pTmpData = (UINT8 *)pData;

    /* loop for all bytes to be written */
    while ( i-- > 0 )
    {
   #if AL_EVENT_ENABLED
        /* the reading of data from the ESC can be interrupted by the
           AL Event ISR, so every byte will be written separate */
        DISABLE_AL_EVENT_INT;
#endif
        /* HBu 24.01.06: wrong parameter ESC_RD */
         AddressingEsc( Address, ESC_WR );

        /* enable the ESC interrupt to get the AL Event ISR the chance to interrupt */
        dummy= WR_CMD(*pTmpData++);


        DESELECT_SPI;//fix int
    #if AL_EVENT_ENABLED
        ENABLE_AL_EVENT_INT;
#endif


        /* next address */
        Address++;
    }
}
#if INTERRUPTS_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves write data.
 \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )    for access.
 \param Len            Access size in Bytes.

\brief  The SPI PDI requires an extra ESC write access functions from interrupts service routines.
        The behaviour is equal to "HW_EscWrite()"
*////////////////////////////////////////////////////////////////////////////////////////
void HW_EscWriteIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
{
    UINT16 i = Len;
    VARVOLATILE UINT16 dummy;
    UINT8 *pTmpData = (UINT8 *)pData;

    /* send the address and command to the ESC */
     ISR_AddressingEsc( Address, ESC_WR );
    /* loop for all bytes to be written */
    while ( i-- > 0 )
    {
        /* start transmission */
        dummy= WR_CMD(*pTmpData);
      /* increment data pointer */
        pTmpData++;
    }

    /* there has to be at least 15 ns + CLK/2 after the transmission is finished
       before the SPI1_SEL signal shall be 1 */
    DESELECT_SPI;
}
#endif //#if INTERRUPTS_SUPPORTED


#if BOOTSTRAPMODE_SUPPORTED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    This function resets the hardware
*////////////////////////////////////////////////////////////////////////////////////////

void HW_RestartTarget(void)
{
}
#endif

#if ESC_EEPROM_EMULATION
/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0 if reload was successful

 \brief    This function is called when the master has request an EEPROM reload during EEPROM emulation

*////////////////////////////////////////////////////////////////////////////////////////
UINT16 HW_EepromReload (void)
{
    return 0;
}
#endif

#if AL_EVENT_ENABLED
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    Interrupt service routine for the PDI interrupt from the EtherCAT Slave Controller

  H743 移植说明: IRQ(PA11)=EXTI11、SYNC0(PB10)=EXTI10、SYNC1(PB14)=EXTI14
  三线共享 EXTI15_10_IRQHandler 一个向量, 按挂起位分发。
  研旭原版是三个独立向量(EXTI15_10/EXTI0/EXTI1), 这里合并。
*////////////////////////////////////////////////////////////////////////////////////////

#if DC_SUPPORTED && _STM32_IO8
void Sync0Isr(void);      /* 前置声明: 定义在本文件后面 */
void Sync1Isr(void);
#endif

void EcatIsr(void)      /* = EXTI15_10_IRQHandler */
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_11) != RESET)   /* ESC AL Event (PDI) */
    {
        ACK_ESC_INT;
        PDI_Isr();
    }
#if DC_SUPPORTED && _STM32_IO8
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_10) != RESET)   /* SYNC0 */
    {
        Sync0Isr();     /* 内部已含 ACK */
    }
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_14) != RESET)   /* SYNC1 */
    {
        Sync1Isr();
    }
#endif
}
#endif     // AL_EVENT_ENABLED


#if DC_SUPPORTED&& _STM32_IO8
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    Interrupt service routine for the interrupts from SYNC0
  H743: 不再是中断向量, 由合并后的 EcatIsr 调用(名字经宏换成 Sync0Isr_H743)
*////////////////////////////////////////////////////////////////////////////////////////

void Sync0Isr(void)
{
    /* H743: 删掉研旭的 GPIO_ToggleBits(GPIOE,GPIO_Pin_2)（SPL + PE2 未接） */
    Sync0_Isr();
    /* reset the interrupt flag */

    ACK_SYNC0_INT;
}
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    Interrupt service routine for the interrupts from SYNC1
*////////////////////////////////////////////////////////////////////////////////////////

void Sync1Isr(void)
{
    Sync1_Isr();
    /* reset the interrupt flag */

    ACK_SYNC1_INT;
}
#endif

#if _STM32_IO8 && ECAT_TIMER_INT
// Timer 2 ISR (1ms) —— H743: 向量名相同, 宏已换 HAL 版
void TimerIsr(void)
{
    DISABLE_ESC_INT();

    ECAT_CheckTimer();

    ECAT_TIMER_ACK_INT;

    ENABLE_ESC_INT();
}

#endif

#endif //#if EL9800_HW
/** @} */
