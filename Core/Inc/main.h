/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Common defines for the application.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* MCU/STM32 HAL */
#include "stm32f1xx_hal.h"

/* Exported functions */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
void Error_Handler(void);

extern volatile uint16_t g_cmdPulse;


/* If other files need to call this, keep it non-static here */
void Initial_Calibration(void);

/* GPIO aliases */
#define LED_Pin           GPIO_PIN_5
#define LED_GPIO_Port     GPIOA
#define Switch_Pin        GPIO_PIN_8
#define Switch_GPIO_Port  GPIOA

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
