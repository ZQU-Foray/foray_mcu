/**
  ******************************************************************************
  * @file           : mx_uart5.h
  * @brief          : Header for mx_uart5.c file.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_stm32c5xx_hal_drivers_license.md file
  * in the same directory as the generated code.
  * If no mx_stm32c5xx_hal_drivers_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef MX_UART5_H
#define MX_UART5_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "stm32_hal.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

/** Primary aliases for UART5_RTS pin */
#define UART5_DE_PIN_PORT                     HAL_GPIOC
#define UART5_DE_PIN_PIN                      HAL_GPIO_PIN_8

/** Primary aliases for UART5_TX pin */
#define UART5_TX_PIN_PORT                     HAL_GPIOC
#define UART5_TX_PIN_PIN                      HAL_GPIO_PIN_12

/* Exported macros -----------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported functions ------------------------------------------------------- */

/******************************************************************************/
/* Exported functions for UART in HAL layer */
/******************************************************************************/
/**
  * @brief mx_uart5_uart init function
  * This function configures the hardware resources used in this example
  * @retval pointer to handle or NULL in case of failure
  */
hal_uart_handle_t *mx_uart5_uart_init(void);

/**
  * @brief  De-initialize mx_uart5_uart instance and return it.
  * @retval None
  */
void mx_uart5_uart_deinit(void);

/**
  * @brief  Get the mx_uart5_uart object.
  * @retval Pointer on the mx_uart5_uartHandle
  */
hal_uart_handle_t *mx_uart5_uart_gethandle(void);

/******************************************************************************/
/*                           UART5 global interrupt                           */
/******************************************************************************/
void UART5_IRQHandler(void);

/******************************************************************************/
/*                      LPDMA1 channel6 global interrupt                      */
/******************************************************************************/
void LPDMA1_CH6_IRQHandler(void);

/******************************************************************************/
/*                      LPDMA1 channel1 global interrupt                      */
/******************************************************************************/
void LPDMA1_CH1_IRQHandler(void);
#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* MX_UART5_H */
