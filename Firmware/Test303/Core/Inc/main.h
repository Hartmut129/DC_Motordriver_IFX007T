/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32f3xx_hal.h"

#include "stm32f3xx_ll_spi.h"
#include "stm32f3xx_ll_bus.h"
#include "stm32f3xx_ll_cortex.h"
#include "stm32f3xx_ll_rcc.h"
#include "stm32f3xx_ll_system.h"
#include "stm32f3xx_ll_utils.h"
#include "stm32f3xx_ll_pwr.h"
#include "stm32f3xx_ll_gpio.h"
#include "stm32f3xx_ll_dma.h"

#include "stm32f3xx_ll_exti.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
/* Global variables shared between main loop and interrupts (defined in main.cpp) */
extern volatile int64_t counter;     ///< Total A/B encoder counts since start.
extern volatile int16_t alive;       ///< Host keep-alive timer [ms], decremented in SysTick.

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
/* Short aliases for GPIO pin states */
#define SET   GPIO_PIN_SET
#define RESET   GPIO_PIN_RESET
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define led_rev2_Pin GPIO_PIN_15
#define led_rev2_GPIO_Port GPIOC
#define led_Pin GPIO_PIN_1
#define led_GPIO_Port GPIOF
#define error_sense_Pin GPIO_PIN_0
#define error_sense_GPIO_Port GPIOA
#define i_sense_Pin GPIO_PIN_1
#define i_sense_GPIO_Port GPIOA
#define batt_sense_Pin GPIO_PIN_2
#define batt_sense_GPIO_Port GPIOA
#define temp_sense_Pin GPIO_PIN_3
#define temp_sense_GPIO_Port GPIOA
#define spi_cs_Pin GPIO_PIN_4
#define spi_cs_GPIO_Port GPIOA
#define pwm2_Pin GPIO_PIN_0
#define pwm2_GPIO_Port GPIOB
#define pwm1_Pin GPIO_PIN_1
#define pwm1_GPIO_Port GPIOB
#define encoder_a_Pin GPIO_PIN_8
#define encoder_a_GPIO_Port GPIOA
#define encoder_b_Pin GPIO_PIN_9
#define encoder_b_GPIO_Port GPIOA
#define usb_pullup_rev2_Pin GPIO_PIN_10
#define usb_pullup_rev2_GPIO_Port GPIOA
#define encoder_b_rev2_Pin GPIO_PIN_15
#define encoder_b_rev2_GPIO_Port GPIOA
#define encoder_a_rev2_Pin GPIO_PIN_3
#define encoder_a_rev2_GPIO_Port GPIOB
#define enable_Pin GPIO_PIN_5
#define enable_GPIO_Port GPIOB
#define servo_pwm_rev2_Pin GPIO_PIN_8
#define servo_pwm_rev2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* Encoder selection - define exactly one:
 *  ENCODER_AB     : incremental A/B encoder on TIM1 (encoder mode)
 *  ENCODER_AS5047 : AS5047P absolute magnetic encoder on SPI1 */
#define ENCODER_AB
//#define ENCODER_AS5047

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
