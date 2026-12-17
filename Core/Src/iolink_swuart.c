successfully downloaded text file (SHA: 94fb2c080b878dae0ac323dacfcc0a056d34882c)/**
 ******************************************************************************
 * @file    iolink_swuart.c
 * @brief   Bit-banged 11-bit IO-Link UART with TIOL112 inversion handling.
 *
 * Timing is paced by the DWT cycle counter; characters are transmitted and
 * received gapless with interrupts disabled (a whole COM3 frame is < 1 ms,
 * so this is acceptable for a PoC).
 *
 * Inversion model (TIOL112 datasheet Tables 8-2 / 8-3):
 *   driver:   TX pin low  -> C/Q HIGH     TX pin high -> C/Q LOW
 *   receiver: C/Q HIGH    -> RX pin low   C/Q LOW    -> RX pin high
 * With s_inverted = true every line level written to the TX pin and every
 * level sampled from the RX pin is complemented, which cancels the
 * transceiver inversion and yields a spec-conformant C/Q waveform.
 ******************************************************************************
 */
#include "iolink_swuart.h"

/* ------------------------------------------------------------------------ */
/* Module state                                                              */
/* ------------------------------------------------------------------------ */
static GPIO_TypeDef *s_tx_port = NULL;
static uint16_t      s_tx_pin  = 0u;
static GPIO_TypeDef *s_rx_port = NULL;
static uint16_t      s_rx_pin  = 0u;
static bool          s_inverted = true;
static uint32_t      s_bit_cycles = 417u;   /* cycles per bit              */
static uint32_t      s_ms_cycles  = 96000u; /* cycles per millisecond     */
static uint32_t      s_baud = 230400u;

/* ------------------------------------------------------------------------ */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------ */

static inline uint32_t sw_dwt(void)
{
    return DWT->CYCCNT;
}

static void sw_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/** Even parity bit of one octet (total number of ones, data + parity, even). */
static inline uint8_t sw_parity8(uint8_t b)
{
    uint8_t ones = 0u;
    while (b != 0u)
    {
        ones++;
        b &= (uint8_t)(b - 1u);
    }
    return (uint8_t)(ones & 1u);
}

/**
 * Drive the TX GPIO so the C/Q line takes the requested level.
 * Compensates the transceiver inversion when s_inverted is set.
 */
static inline void sw_line_level(bool line_high)
{
    bool pin_high = s_inverted ? (!line_high) : line_high;

    if (pin_high)
    {
        s_tx_port->BSRR = s_tx_pin;
    }
    else
    {
        s_tx_port->BSRR = (uint32_t)s_tx_pin << 16u;
    }
}

/** Raw RX pin state. */
static inline bool sw_rx_pin(void)
{
    return (s_rx_port->IDR & s_rx_pin) != 0u;
}

/** True when the C/Q line is at a LOW level at the RX pin. */
static inline bool sw_rx_line_low(void)
{
    return sw_rx_pin() == s_inverted;
}

/** Busy-wait until the DWT counter passes the target timestamp. */
static inline void sw_wait(uint32_t target)
{
    while ((int32_t)(sw_dwt() - target) < 0)
    {
        /* busy wait */
    }
}

/** Enable the GPIO bank clocks for the used ports (A..E covered). */
static void sw_gpio_clocks(void)
{
    if ((s_tx_port == GPIOA) || (s_rx_port == GPIOA))
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    }
    if ((s_tx_port == GPIOB) || (s_rx_port == GPIOB))
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    }
    if ((s_tx_port == GPIOC) || (s_rx_port == GPIOC))
    {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    }
    if ((s_tx_port == GPIOD) || (s_rx_port == GPIOD))
    {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    }
    if ((s_tx_port == GPIOE) || (s_rx_port == GPIOE))
    {
        __HAL_RCC_GPIOE_CLK_ENABLE();
    }
}

/* ------------------------------------------------------------------------ */
/* Public API                                                               */
/* ------------------------------------------------------------------------ */

void swuart_init(GPIO_TypeDef *tx_port, uint16_t tx_pin,
                 GPIO_TypeDef *rx_port, uint16_t rx_pin,
                 bool inverted, uint32_t baud)
{
    GPIO_InitTypeDef gpio = {0};

    s_tx_port  = tx_port;
    s_tx_pin   = tx_pin;
    s_rx_port  = rx_port;
    s_rx_pin   = rx_pin;
    s_inverted = inverted;

    sw_dwt_init();
    sw_gpio_clocks();

    /* TX pin: plain push-pull output, line released to idle HIGH */
    gpio.Pin   = tx_pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(tx_port, &gpio);
    sw_line_level(true);

    /* RX pin: plain input */
    gpio.Pin  = rx_pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(rx_port, &gpio);

    swuart_set_baud(baud);
}

void swuart_set_baud(uint32_t baud)
{
    if ((baud != 230400u) && (baud != 38400u) && (baud != 4800u))
    {
        return; /* only the IO-Link COM rates make sense here */
    }
    s_baud      = baud;
    s_bit_cycles = (SystemCoreClock + baud - 1u) / baud;
    s_ms_cycles  = SystemCoreClock / 1000u;
}

uint32_t swuart_get_baud(void)
{
    return s_baud;
}

swuart_result_t swuart_send(const uint8_t *data, uint16_t len)
{
    uint32_t prim = __get_PRIMASK();

    if ((s_tx_port == NULL) || (data == NULL) || (len == 0u))
    {
        return SWUART_ERR_FRAMING; /* not initialised / nothing to send */
    }

    __disable_irq();

    for (uint16_t i = 0u; i < len; i++)
    {
        const uint8_t b   = data[i];
        const bool    par = (sw_parity8(b) != 0u);
        uint32_t target = sw_dwt() + s_bit_cycles;

        sw_line_level(false); /* start bit */

        for (uint8_t k = 0u; k < 8u; k++) /* data bits, LSB first */
        {
            sw_wait(target);
            sw_line_level(((b >> k) & 1u) != 0u);
            target += s_bit_cycles;
        }

        sw_wait(target); /* even parity bit */
        sw_line_level(par);
        target += s_bit_cycles;

        sw_wait(target); /* stop bit */
        sw_line_level(true);
        target += s_bit_cycles;

        sw_wait(target); /* stop bit completed; next char may follow at once */
    }

    if (prim == 0u)
    {
        __enable_irq();
    }
    return SWUART_OK;
}

swuart_result_t swuart_recv(uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    uint32_t prim    = __get_PRIMASK();
    uint32_t deadline;

    if ((s_rx_port == NULL) || (buf == NULL) || (len == 0u))
    {
        return SWUART_ERR_FRAMING;
    }

    __disable_irq();
    deadline = sw_dwt() + (timeout_ms * s_ms_cycles);

    for (uint16_t i = 0u; i < len; i++)
    {
        uint8_t  b = 0u;
        uint32_t target;

        /* Wait for the idle HIGH level first: a line stuck LOW must not
         * fake a start bit (it used to return FRAMING instantly). */
        while (sw_rx_line_low())
        {
            if ((int32_t)(sw_dwt() - deadline) >= 0)
            {
                if (prim == 0u)
                {
                    __enable_irq();
                }
                return SWUART_ERR_TIMEOUT;
            }
        }

        /* Wait for the start edge: C/Q pulled LOW by the device */
        while (!sw_rx_line_low())
        {
            if ((int32_t)(sw_dwt() - deadline) >= 0)
            {
                if (prim == 0u)
                {
                    __enable_irq();
                }
                return SWUART_ERR_TIMEOUT;
            }
        }

        target = sw_dwt() + s_bit_cycles + (s_bit_cycles / 2u); /* mid of bit 0 */

        for (uint8_t k = 0u; k < 8u; k++) /* data bits, LSB first */
        {
            sw_wait(target);
            if (!sw_rx_line_low())
            {
                b |= (uint8_t)(1u << k); /* line HIGH = logic 1 */
            }
            target += s_bit_cycles;
        }

        sw_wait(target); /* parity bit */
        {
            bool par_line = !sw_rx_line_low(); /* line level of the parity bit */
            bool stop_ok;

            target += s_bit_cycles;

            sw_wait(target); /* mid-stop */
            stop_ok = !sw_rx_line_low(); /* line must be HIGH again */
            target += s_bit_cycles / 2u;  /* remainder of the stop bit */

            sw_wait(target);

            if (!stop_ok)
            {
                if (prim == 0u)
                {
                    __enable_irq();
                }
                return SWUART_ERR_FRAMING;
            }
            if ((sw_parity8(b) != 0u) != par_line)
            {
                if (prim == 0u)
                {
                    __enable_irq();
                }
                return SWUART_ERR_PARITY;
            }
        }

        buf[i] = b;
    }

    if (prim == 0u)
    {
        __enable_irq();
    }
    return SWUART_OK;
}

void swuart_drive_line_low(void)
{
    sw_line_level(false);
}

void swuart_drive_line_high(void)
{
    sw_line_level(true);
}

void swuart_release_to_idle(void)
{
    sw_line_level(true);
}

bool swuart_line_level(void)
{
    return !sw_rx_line_low();
}
