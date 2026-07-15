/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32l0xx_it.c
  * @brief   Interrupt Service Routines — transmitter project with FreeRTOS
  *
  * IMPORTANT: SVC_Handler, PendSV_Handler, SysTick_Handler are defined
  * inside FreeRTOS port.c — DO NOT redefine them here.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "stm32l0xx_it.h"

/* USER CODE BEGIN EV */
extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef  hi2c1;
extern TIM_HandleTypeDef  htim21;
/* USER CODE END EV */

/* Core handlers NOT handled by FreeRTOS */
void NMI_Handler(void)       { while(1){} }
void HardFault_Handler(void) { while(1){} }

/* SVC_Handler    — defined in FreeRTOS port.c — DO NOT add here */
/* PendSV_Handler — defined in FreeRTOS port.c — DO NOT add here */
/* SysTick_Handler— defined in FreeRTOS port.c — DO NOT add here */

/* TIM21 — FreeRTOS HAL timebase */
void TIM21_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim21);
}

/* I2C1 — sensors + OLED */
void I2C1_IRQHandler(void)
{
    if(hi2c1.Instance->ISR & (I2C_FLAG_BERR|I2C_FLAG_ARLO|I2C_FLAG_OVR))
        HAL_I2C_ER_IRQHandler(&hi2c1);
    else
        HAL_I2C_EV_IRQHandler(&hi2c1);
}

/* USART2 — PuTTY */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}
