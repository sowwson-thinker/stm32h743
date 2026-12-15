/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define KEY1_Pin GPIO_PIN_2
#define KEY1_GPIO_Port GPIOH
#define I2C_SCL_Pin GPIO_PIN_4
#define I2C_SCL_GPIO_Port GPIOH
#define I2C_SDA_Pin GPIO_PIN_5
#define I2C_SDA_GPIO_Port GPIOH
#define ECAT_CS_Pin GPIO_PIN_4
#define ECAT_CS_GPIO_Port GPIOA
#define ERR_LED_Pin GPIO_PIN_0
#define ERR_LED_GPIO_Port GPIOB
#define RUN_LED_Pin GPIO_PIN_1
#define RUN_LED_GPIO_Port GPIOB
#define Sync0_Pin GPIO_PIN_10
#define Sync0_GPIO_Port GPIOB
#define KEY0_Pin GPIO_PIN_11
#define KEY0_GPIO_Port GPIOH
#define I2C_INT_Pin GPIO_PIN_12
#define I2C_INT_GPIO_Port GPIOB
#define Sync1_Pin GPIO_PIN_14
#define Sync1_GPIO_Port GPIOB
#define ECAT_IRQ_Pin GPIO_PIN_11
#define ECAT_IRQ_GPIO_Port GPIOA
#define ECAT_RESET_Pin GPIO_PIN_12
#define ECAT_RESET_GPIO_Port GPIOA
#define MOTOR_ENA_Pin GPIO_PIN_3
#define MOTOR_ENA_GPIO_Port GPIOD
#define MOTOR_DIR_Pin GPIO_PIN_6
#define MOTOR_DIR_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
