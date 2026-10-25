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
/* 系统运行模式定义 */
#define SYSTEM_MODE_DEBUG      0   /* 调试自检模式: 运行 debug.h 中指定的底层或全程测试 */
#define SYSTEM_MODE_APP        1   /* 业务主控模式: 启动 USB CDC 上位机通讯与智能分拣闭环 */

/* 默认模式配置 (若 main.c 未重定义则以此为准) */
#ifndef SYSTEM_RUN_MODE
#define SYSTEM_RUN_MODE     SYSTEM_MODE_DEBUG
#endif

/* 板载心跳指示灯配置 (PH10, 推挽输出) */
#define LED_HEARTBEAT_PORT     GPIOH
#define LED_HEARTBEAT_PIN      GPIO_PIN_10
#define LED_HEARTBEAT_TOGGLE() HAL_GPIO_TogglePin(LED_HEARTBEAT_PORT, LED_HEARTBEAT_PIN)
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
