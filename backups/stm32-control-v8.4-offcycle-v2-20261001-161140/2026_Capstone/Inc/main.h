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
#include "stm32f4xx_hal.h"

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
#define MOTOR_RR_ENC_A_Pin GPIO_PIN_0
#define MOTOR_RR_ENC_A_GPIO_Port GPIOA
#define MOTOR_RR_ENC_B_Pin GPIO_PIN_1
#define MOTOR_RR_ENC_B_GPIO_Port GPIOA
#define UNO_UART_TX_Pin GPIO_PIN_2
#define UNO_UART_TX_GPIO_Port GPIOA
#define UNO_UART_RX_Pin GPIO_PIN_3
#define UNO_UART_RX_GPIO_Port GPIOA
#define MPU6050_UNUSED_PA4_Pin GPIO_PIN_4
#define MPU6050_UNUSED_PA4_GPIO_Port GPIOA
#define MPU6050_SCL_Pin GPIO_PIN_5
#define MPU6050_SCL_GPIO_Port GPIOA
#define MPU6050_UNUSED_PA6_Pin GPIO_PIN_6
#define MPU6050_UNUSED_PA6_GPIO_Port GPIOA
#define MPU6050_SDA_Pin GPIO_PIN_7
#define MPU6050_SDA_GPIO_Port GPIOA
#define MPU6050_INT_Pin GPIO_PIN_5
#define MPU6050_INT_GPIO_Port GPIOC
#define DEBUG_UART_TX_Pin GPIO_PIN_10
#define DEBUG_UART_TX_GPIO_Port GPIOB
#define DEBUG_UART_RX_Pin GPIO_PIN_11
#define DEBUG_UART_RX_GPIO_Port GPIOB
#define MOTOR_FL_EN_Pin GPIO_PIN_12
#define MOTOR_FL_EN_GPIO_Port GPIOB
#define MOTOR_FR_EN_Pin GPIO_PIN_13
#define MOTOR_FR_EN_GPIO_Port GPIOB
#define MOTOR_RL_EN_Pin GPIO_PIN_14
#define MOTOR_RL_EN_GPIO_Port GPIOB
#define MOTOR_RR_EN_Pin GPIO_PIN_15
#define MOTOR_RR_EN_GPIO_Port GPIOB
#define MOTOR_RL_RPWM_Pin GPIO_PIN_6
#define MOTOR_RL_RPWM_GPIO_Port GPIOC
#define MOTOR_RL_LPWM_Pin GPIO_PIN_7
#define MOTOR_RL_LPWM_GPIO_Port GPIOC
#define MOTOR_FL_RPWM_Pin GPIO_PIN_8
#define MOTOR_FL_RPWM_GPIO_Port GPIOA
#define MOTOR_FL_LPWM_Pin GPIO_PIN_9
#define MOTOR_FL_LPWM_GPIO_Port GPIOA
#define MOTOR_FR_RPWM_Pin GPIO_PIN_10
#define MOTOR_FR_RPWM_GPIO_Port GPIOA
#define MOTOR_FR_LPWM_Pin GPIO_PIN_11
#define MOTOR_FR_LPWM_GPIO_Port GPIOA
#define MOTOR_FL_ENC_A_Pin GPIO_PIN_15
#define MOTOR_FL_ENC_A_GPIO_Port GPIOA
#define MOTOR_FL_ENC_B_Pin GPIO_PIN_3
#define MOTOR_FL_ENC_B_GPIO_Port GPIOB
#define MOTOR_FR_ENC_A_Pin GPIO_PIN_4
#define MOTOR_FR_ENC_A_GPIO_Port GPIOB
#define MOTOR_FR_ENC_B_Pin GPIO_PIN_5
#define MOTOR_FR_ENC_B_GPIO_Port GPIOB
#define MOTOR_RL_ENC_A_Pin GPIO_PIN_6
#define MOTOR_RL_ENC_A_GPIO_Port GPIOB
#define MOTOR_RL_ENC_B_Pin GPIO_PIN_7
#define MOTOR_RL_ENC_B_GPIO_Port GPIOB
#define MOTOR_RR_RPWM_Pin GPIO_PIN_8
#define MOTOR_RR_RPWM_GPIO_Port GPIOB
#define MOTOR_RR_LPWM_Pin GPIO_PIN_9
#define MOTOR_RR_LPWM_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* Compatibility for orphaned SPI source files until CubeMX regenerates them. */
#define ICM20948_SCK_Pin MPU6050_SCL_Pin
#define ICM20948_SCK_GPIO_Port MPU6050_SCL_GPIO_Port
#define ICM20948_MISO_Pin MPU6050_UNUSED_PA6_Pin
#define ICM20948_MISO_GPIO_Port MPU6050_UNUSED_PA6_GPIO_Port
#define ICM20948_MOSI_Pin MPU6050_SDA_Pin
#define ICM20948_MOSI_GPIO_Port MPU6050_SDA_GPIO_Port

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
