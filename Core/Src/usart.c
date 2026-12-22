/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include <stdio.h>

/* ==========================================================================
 * 一、禁用半主机（Arm Compiler 6 写法）
 * 三件套（本段声明 + 下面的 fputc + _sys_* 桩）必须在同一个参与编译的
 * C 文件里，分开放就失效。AC5 的 #pragma import 在 AC6 下无效。
 * ========================================================================== */
#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050)
__asm(".global __use_no_semihosting\n\t");
__asm(".global __ARM_use_no_argv\n\t");
#else
#pragma import(__use_no_semihosting)
#endif

/* ==========================================================================
 * 二、printf 输出通路
 * 当前为字符级直写 TDR；ring 缓冲 + DMA 为预留通路，尚未有写入点。
 * 注意：直写与 DMA 不要同时启用，二者抢同一个 USART1。
 * ========================================================================== */
#define UTX_SIZE 1024u
static uint8_t utx_ring[UTX_SIZE] __attribute__((aligned(32)));
static volatile uint16_t utx_head = 0;     /* 生产端(printf)写入位置 */
static volatile uint16_t utx_tail = 0;     /* DMA 消费位置 */
static volatile uint16_t utx_dma_len = 0;  /* 本次 DMA 搬运的字节数 */
static volatile uint8_t  utx_busy = 0;

/* ????? DMA ???,????????? DMA ?? */
static void utx_start(void)
{
    uint16_t len;

    if (utx_busy || (utx_head == utx_tail))
    {
        return;
    }
    /* 环形缓冲：从 tail 到 head，跨尾时先发到缓冲末端 */
    len = (utx_head > utx_tail) ? (uint16_t)(utx_head - utx_tail)
                                : (uint16_t)(UTX_SIZE - utx_tail);
    /* H7 带 D-Cache：写回数据，保证 DMA 读到最新内容 */
    uint32_t addr = (uint32_t)&utx_ring[utx_tail] & ~31U;
    int32_t  size = (int32_t)((len + ((uint32_t)&utx_ring[utx_tail] - addr) + 31U) & ~31U);
    SCB_CleanDCache_by_Addr((uint32_t *)addr, size);

    utx_dma_len = len;
    utx_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart1, &utx_ring[utx_tail], len) != HAL_OK)
    {
        utx_busy = 0;                           /* ????,????,???? */
    }
}

/* 字符级输出：printf 每输出一个字符都会回调这里，签名固定不能改 */
int fputc(int ch, FILE *f)
{
    (void)f;
    while ((USART1->ISR & USART_ISR_TC) == 0u)  /* 等 TC(bit6) 置位，等价 0x40 */
    {
    }
    USART1->TDR = (uint8_t)ch;
    return ch;
}

/* ==========================================================================
 * 三、stdio 底层桩
 * __use_no_semihosting 的检查覆盖全部半主机入口，链接器一次只报第一个，
 * 这里一次性把文件层通路收下来，避免补一个再冒一个。
 * 签名必须与库中声明一致，不要改动参数类型与返回值类型。
 * ========================================================================== */
int _sys_open(const char *name, int openmode)
{
    (void)name;
    (void)openmode;
    return 1;   /* 非负即成功；stdout/stdin/stderr 共用此句柄 */
}

int _sys_close(int fh)
{
    (void)fh;
    return 0;
}

int _sys_write(int fh, const unsigned char *buf, unsigned int len, int mode)
{
    (void)fh;
    (void)mode;
    for (unsigned int i = 0u; i < len; i++)
    {
        while ((USART1->ISR & USART_ISR_TC) == 0u)
        {
        }
        USART1->TDR = (uint8_t)buf[i];
    }
    return 0;
}

int _sys_read(int fh, unsigned char *buf, unsigned int len, int mode)
{
    (void)fh;
    (void)buf;
    (void)len;
    (void)mode;
    return 0;
}

int _sys_istty(int fh)
{
    (void)fh;
    return 1;   /* 按终端处理：不做块缓冲，输出立刻可见 */
}

int _sys_seek(int fh, long pos)
{
    (void)fh;
    (void)pos;
    return -1;
}

int _sys_ensure(int fh)
{
    (void)fh;
    return 0;
}

long _sys_flen(int fh)
{
    (void)fh;
    return 0L;
}

/* 退出与字符写：标准库要求存在的两个符号 */
void _sys_exit(int x)
{
    (void)x;
    for (;;)
    {
    }
}

void _ttywrch(int ch)
{
    (void)ch;
}

/* DMA ??????:?? tail,??????????? */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        utx_tail = (uint16_t)((utx_tail + utx_dma_len) & (UTX_SIZE - 1u));
        utx_busy = 0;
        utx_start();                            /* ???? */
    }
}
/* UART ????:?????,???? DMA,?????? */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_PEFLAG(huart);    /* ? Parity ?? */
        __HAL_UART_CLEAR_FEFLAG(huart);    /* ? Frame ?? */
        __HAL_UART_CLEAR_NEFLAG(huart);    /* ? Noise ?? */
        __HAL_UART_CLEAR_OREFLAG(huart);   /* ? Overrun ?? */
        huart->ErrorCode = HAL_UART_ERROR_NONE;

        utx_busy = 0;        /* ????,tail ??(?????) */
        utx_start();         /* ?????? */
    }
}
/* USER CODE END 0 */

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 DMA Init */
    /* USART1_TX Init */
    hdma_usart1_tx.Instance = DMA2_Stream7;
    hdma_usart1_tx.Init.Request = DMA_REQUEST_USART1_TX;
    hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_tx.Init.Mode = DMA_NORMAL;
    hdma_usart1_tx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart1_tx);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USART1 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmatx);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

