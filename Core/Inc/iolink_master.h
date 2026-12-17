successfully downloaded text file (SHA: 01a3f871ff18177018b34cd4fcafce142a549d22)successfully downloaded text file (SHA: a49d7dbfe94441eda204fb8d14b3fa712156ebdf)/**
 ******************************************************************************
 * @file    iolink_master.h
 * @brief   Minimal IO-Link (IEC 61131-9, v1.1.x wired) master data link layer
 *          for the Pepperl+Fuchs ENA36IL-R***-IO-Link absolute rotary encoder.
 *
 *          Hardware: STM32F405 + TIOL112 (master mode: ILIM_ADJ pin grounded)
 *          connected to the sensor L+, L- and C/Q lines.
 *          The TIOL112 TXD/RXD pins are wired to USART2 (PA2/PA3).
 *
 *          The M-sequence frame format, checksum (A.1.6, seed 0x52, 8->6 bit
 *          compression), Direct Parameter Page 1 layout (Table B.1) and the
 *          segmented ISDU transport follow the IO-Link Interface and System
 *          Specification V1.1.3.
 ******************************************************************************
 */
#ifndef IOLINK_MASTER_H
#define IOLINK_MASTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/** Result codes */
typedef enum
{
    IOL_OK = 0,           /**< Success */
    IOL_ERR_TIMEOUT,      /**< Device did not answer in time */
    IOL_ERR_CHECKSUM,     /**< Frame checksum mismatch */
    IOL_ERR_PARAM,        /**< Device reported invalid data / bad parameters */
    IOL_ERR_UNSUPPORTED,  /**< Capability not supported by this master */
    IOL_ERR_STATE,        /**< Call in wrong communication state */
    IOL_ERR_HW            /**< UART/GPIO failure */
} iol_result_t;

/** Direct Parameter Page 1 decode (Table B.1 / Figures B.2-B.5) */
typedef struct
{
    uint8_t  min_cycle_raw;     /**< Raw DPP1 octet 0x02                        */
    uint16_t min_cycle_100us;   /**< Decoded minimum cycle time in 100us units  */
    uint8_t  mseq_capability;   /**< Raw DPP1 octet 0x03                        */
    bool     isdu_supported;    /**< Bit 0 of mseq_capability                   */
    uint8_t  operate_mseq_code; /**< Bits 3..1 of mseq_capability (Table A.10)  */
    uint8_t  revision_id;      /**< DPP1 octet 0x04 (0x10 = 1.0, 0x11 = 1.1)   */
    uint8_t  pd_in_len;        /**< Process-data input length in octets        */
    uint8_t  pd_out_len;       /**< Process-data output length in octets       */
    uint16_t vendor_id;        /**< DPP1 octets 0x07/0x08                      */
    uint32_t device_id;        /**< DPP1 octets 0x09/0x0A/0x0B                 */
    uint32_t baud;             /**< Established COM rate                       */
    uint8_t  ckt_type;         /**< CKT M-sequence type bits (0x00/0x40/0x80)  */
    uint8_t  od_len;           /**< On-request-data octets per OPERATE cycle   */
} iol_device_info_t;

/**
 * @brief Attach the UART connected to the TIOL112 (USART2 in this project).
 * @note  The UART must be configured 230400-4800 8 data bits + EVEN parity
 *        + 1 stop bit (on STM32: word length 9B + even parity). The IOC in
 *        this repository is already set up this way.
 */
void iolink_master_attach(UART_HandleTypeDef *huart);

/**
 * @brief  Emit the wake-up request (WURQ): pulls C/Q low for >= 80 us through
 *         the TIOL112 (master mode current sink) by driving the USART TX pin
 *         low, then restores the UART alternate function.
 */
void iolink_master_wake(void);

/**
 * @brief  Establish communication with the device.
 *         - Wake-up request
 *         - Baud sweep COM3 -> COM2 -> COM1 with the Type_0 startup probe
 *           (page read of DPP1 address 0x02, MinCycleTime)
 *         - Read Direct Parameter Page 1 (0x02 .. 0x0B)
 *         - Write MasterCommand = DeviceOperate (0x99) -> OPERATE
 * @param  info  Filled with the decoded device identity and capabilities.
 * @return IOL_OK on success, error code otherwise (retry afterwards).
 */
iol_result_t iolink_master_establish(iol_device_info_t *info);

/**
 * @brief  One cyclic OPERATE M-sequence: read the process-data input register.
 * @param  pd_in     Output buffer, at least iolink_master_info()->pd_in_len
 *                   octets. Content on success: raw process data octets
 *                   (big-endian octet order on the wire).
 * @param  cks_flags Device CKS octet: bit7 = event pending,
 *                   bit6 = PD invalid (1 = invalid).
 * @return IOL_OK on a checksum-verified exchange.
 */
iol_result_t iolink_master_cycle(uint8_t *pd_in, uint8_t *cks_flags);

/**
 * @brief  Segmented ISDU read (16-bit index + subindex, Table A.12/A.13).
 *         Runs 2..n OPERATE M-sequences on the ISDU communication channel.
 * @param  index     ISDU index (e.g. 0x0015 SerialNumber).
 * @param  subindex  ISDU subindex (0 for simple objects).
 * @param  data      Output buffer for the payload octets (after the response
 *                   header, without CHKPDU).
 * @param  inout_len In: buffer size. Out: payload length.
 * @param  isdu_error Optional; receives ErrorCode<<8|AdditionalCode on a
 *                   negative device response.
 * @return IOL_OK on success.
 */
iol_result_t iolink_master_isdu_read(uint16_t index, uint8_t subindex,
                                     uint8_t *data, uint8_t *inout_len,
                                     uint16_t *isdu_error);

/**
 * Idle C/Q line level measured before the last wake-up (true = HIGH).
 * A LOW idle line means the sensor drives (or leaves) the line low in SIO
 * mode, so the wake-up pulse is generated by SOURCING current (pulling the
 * line HIGH) per the IO-Link wake-up definition.
 */
/**
 * Result of the last M-sequence on the wire: "OK", "TIMEOUT", "PARITY",
 * "FRAMING" or "SEND". PARITY/FRAMING mean the device answered but the
 * software UART rejected the received frame.
 */
const char *iolink_master_last_phy_error(void);

/**
 * Per-baud results of the probe M-sequences of the last establish attempt,
 * e.g. "COM3:PARITY COM2:TIMEOUT COM1:TIMEOUT" (points to a static buffer).
 */
const char *iolink_master_probe_report(void);

bool iolink_master_cq_idle_high(void);

/** Device info of the last successful iolink_master_establish(). */
const iol_device_info_t *iolink_master_info(void);

/** Decoded minimum cycle time in milliseconds (rounded up, >= 2 ms). */
uint32_t iolink_master_min_cycle_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* IOLINK_MASTER_H */
