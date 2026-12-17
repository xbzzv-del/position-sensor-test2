/**
 ******************************************************************************
 * @file    iolink_swuart.h
 * @brief   Bit-banged 11-bit IO-Link UART (1 start, 8 data, even parity,
 *          1 stop) with configurable transceiver-level inversion.
 *
 *          Purpose: PoC for the TIOL112 transceiver, whose digital TX input
 *          and RX output are LEVEL-INVERTED relative to the C/Q line
 *          (datasheet Tables 8-2 / 8-3). The STM32F4 USART cannot invert
 *          its TX/RX polarity, so instead of hardware inverter gates this
 *          software UART writes and samples the GPIO pins in the inverted
 *          domain, producing a C/Q waveform that conforms to the
 *          IO-Link specification (idle HIGH, start bit LOW).
 ******************************************************************************
 */
#ifndef IOLINK_SWUART_H
#define IOLINK_SWUART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    SWUART_OK = 0,
    SWUART_ERR_TIMEOUT,  /**< No start edge within the timeout            */
    SWUART_ERR_PARITY,   /**< Received even-parity bit mismatch          */
    SWUART_ERR_FRAMING   /**< Stop bit was not a line-high level        */
} swuart_result_t;

/**
 * @brief Configure the software UART.
 * @param tx_port / tx_pin  GPIO driving the TIOL112 TX pin (PA2 here).
 * @param rx_port / rx_pin  GPIO driven by the TIOL112 RX pin (PA3 here).
 * @param inverted  true: transceiver interface is level-inverted (direct
 *                  TIOL112 wiring); false: inverters added in hardware.
 * @param baud      Initial COM rate (230400 / 38400 / 4800).
 */
void swuart_init(GPIO_TypeDef *tx_port, uint16_t tx_pin,
                 GPIO_TypeDef *rx_port, uint16_t rx_pin,
                 bool inverted, uint32_t baud);

/** Switch the COM rate (230400 / 38400 / 4800). */
void swuart_set_baud(uint32_t baud);

/** Current COM rate. */
uint32_t swuart_get_baud(void);

/**
 * Blocking gapless transmit of len octets; even parity is generated per
 * octet. Interrupts are disabled for the duration of the frame.
 */
swuart_result_t swuart_send(const uint8_t *data, uint16_t len);

/**
 * Blocking receive of exactly len octets, 11-bit frames, even parity
 * checked, stop bit verified. Interrupts are disabled for the duration.
 * @return SWUART_OK when all octets arrived, SWUART_ERR_TIMEOUT otherwise.
 */
swuart_result_t swuart_recv(uint8_t *buf, uint16_t len, uint32_t timeout_ms);

/** Drive the C/Q line LOW (wake-up pulse for a line that idles HIGH). */
void swuart_drive_line_low(void);

/** Drive the C/Q line HIGH (wake-up pulse for a line that idles LOW). */
void swuart_drive_line_high(void);

/** Release the C/Q line to the idle HIGH state. */
void swuart_release_to_idle(void);

/** Current C/Q line level as seen at the transceiver (true = high). */
bool swuart_line_level(void);

#ifdef __cplusplus
}
#endif

#endif /* IOLINK_SWUART_H */
