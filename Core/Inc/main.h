/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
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
extern "C"
{
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "rtthread.h"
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

/* USER CODE BEGIN Private defines */

#define USE_SHAKE_FRONT_SENSOR 0
#define USE_SHAKE_TUBE_SENSOR 0

#define debug_error(file, fmt, ...) rt_kprintf(file fmt, ##__VA_ARGS__)
#define debug_warning(file, fmt, ...) rt_kprintf(file fmt, ##__VA_ARGS__)
#define debug_printf(file, fmt, ...) rt_kprintf(file fmt, ##__VA_ARGS__)

#define HARDWART_VERSION 2404
#define SOFTWARE_VERSION "1.1.0.3"

#define FLASH_APP1_ADDR         0x08020000
#define FLASH_APP2_ADDR         0x08040000
#define UPDATA_FLAG             0x08004000
#define UPDATA_STATE            0x08004004
#define UPDATA_OFF              0xFFFFFFFF
#define UPDATA_ON               0x00000000

  enum PWM_CH
  {
    CH_1 = TIM_CHANNEL_1,
    CH_2 = TIM_CHANNEL_2,
    CH_3 = TIM_CHANNEL_3,
    CH_4 = TIM_CHANNEL_4,
  };

  typedef enum
  {
    CCW = 0, 
    CW = 1,  
  } DIR;

  typedef enum
  {
    OFF,
    ON
  } EN_STATE;
  
  typedef enum
  {
    UNCHECK = 0,
    CHECK,
  } SENSOR_STATE;
  /* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
