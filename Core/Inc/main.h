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
#include "stm32f1xx_hal.h"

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
#define Current_Pin GPIO_PIN_0
#define Current_GPIO_Port GPIOA
#define Temprature_Pin GPIO_PIN_1
#define Temprature_GPIO_Port GPIOA
#define Votage_Pin GPIO_PIN_2
#define Votage_GPIO_Port GPIOA
#define Power_On_Pin GPIO_PIN_7
#define Power_On_GPIO_Port GPIOA
#define SCREEN_TX_Pin GPIO_PIN_10
#define SCREEN_TX_GPIO_Port GPIOB
#define SCREEN_RX_Pin GPIO_PIN_11
#define SCREEN_RX_GPIO_Port GPIOB
#define PWM_R_Pin GPIO_PIN_8
#define PWM_R_GPIO_Port GPIOA
#define PWM_L_Pin GPIO_PIN_9
#define PWM_L_GPIO_Port GPIOA
#define Signal_Tx_Pin GPIO_PIN_6
#define Signal_Tx_GPIO_Port GPIOB
#define Signal_Rx_Pin GPIO_PIN_7
#define Signal_Rx_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
