/**
 ******************************************************************************
 * @file    iolink_app.h
 * @brief   Application glue: bring up the IO-Link master, identify the
 *          encoder (VendorID / SerialNumber) and stream the position register.
 ******************************************************************************
 */
#ifndef IOLINK_APP_H
#define IOLINK_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/**
 * @brief Initialise the application. Call once after all MX peripherals are up.
 * @param iol_uart UART wired to the TIOL112 transceiver (USART2 here).
 * @param dbg_uart Debug console UART (UART4 here).
 */
void iolink_app_init(UART_HandleTypeDef *iol_uart, UART_HandleTypeDef *dbg_uart);

/** Poll function; call as fast as possible from the main loop. Non-blocking
 *  between communication states, blocking during M-sequence transactions. */
void iolink_app_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* IOLINK_APP_H */
