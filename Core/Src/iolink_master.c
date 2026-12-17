/**
 ******************************************************************************
 * @file    iolink_master.c
 * @brief   Minimal IO-Link v1.1.x wired master data link layer.
 *
 *          PoC BIT-BANGED VERSION: the USART2 hardware is replaced by the
 *          software UART in iolink_swuart.c, which compensates the
 *          level-inverted digital interface of the TIOL112 (datasheet
 *          Tables 8-2 / 8-3) in firmware. No hardware inverter gates are
 *          needed for this build.
 *
 *          Implements exactly what is needed to talk to an IO-Link v1.1
 *          sensor (P+F ENA36IL-R***-IO-Link):
 *            - wake-up request (WURQ) via the TIOL112 master-mode line driver
 *            - startup probe, Direct Parameter Page 1 readout
 *            - MasterCommand = DeviceOperate
 *            - cyclic process-data exchange (Type 0/1/2 M-sequences)
 *            - segmented ISDU read (e.g. SerialNumber, index 0x0015)
 *
 *          Frame format (IO-Link spec V1.1.3, Annex A):
 *            Master:  MC | CKT | DataOUT...          (checksum in CKT)
 *            Device:  [OD...] [PD-in...] CKS         (checksum in CKS)
 *            MC  = RW(1=read) | CommChannel(2) | Address(5)
 *            CKT = MSeqType(2) | Checksum6(6)
 *            CKS = Event(1) | PDInvalid(1) | Checksum6(6)
 *            Checksum6 = XOR of all octets (seed 0x52, CKT/CKS checksum bits
 *                        zeroed) compressed 8->6 bits (A.1.6).
 ******************************************************************************
 */
#include "iolink_master.h"
#include "iolink_swuart.h"
#include "main.h" /* PAN_SENSOR_EN label macros (TIOL112 EN on PB14) */
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------------ */
/* Configuration: USART2 pins on this board (PA2 = TIOL112 TXD, PA3 = RXD)   */
/* ------------------------------------------------------------------------ */
#define IOL_TX_GPIO_PORT   GPIOA
#define IOL_TX_PIN        GPIO_PIN_2
#define IOL_RX_GPIO_PORT   GPIOA
#define IOL_RX_PIN        GPIO_PIN_3

/* 1 = TIOL112 wired directly to the STM32 (interface is level-inverted).
 * 0 = hardware inverter gates were added between USART2 and the TIOL112. */
#define IOL_PHY_INVERTED  1

/* --- TIOL112 EN control ---------------------------------------------------
 * The TIOL112 EN pin is wired to PAN_SENSOR_EN (PB14) on this board.
 * EN high enables the C/Q driver (transmit / wake-up pulse), EN low puts it
 * in Hi-Z so the device can drive the line during its reply.
 *
 * NOTE: main.c drives PAN_SENSOR_EN high once at startup; that call is now
 * redundant (iolink_master_attach() takes ownership of the pin and releases
 * it). It is harmless because it runs BEFORE iolink_app_init(), but it can
 * be deleted from the "USER CODE BEGIN 2" section.
 */
#define IOL_PHY_EN_CONTROLLED 1
#ifdef PAN_SENSOR_EN_GPIO_Port
#define IOL_PHY_EN_GPIO_PORT  PAN_SENSOR_EN_GPIO_Port
#define IOL_PHY_EN_PIN       PAN_SENSOR_EN_Pin
#else
#define IOL_PHY_EN_GPIO_PORT  GPIOB      /* PAN_SENSOR_EN = PB14 */
#define IOL_PHY_EN_PIN       GPIO_PIN_14
#endif
/* 0 = toggle EN per TX/RX phase (spec-correct master behaviour).
 * 1 = hold PAN_SENSOR_EN (PB14) permanently HIGH. Set this if PB14 also
 *     gates the 24 V supply of the sensor port: toggling it would cut the
 *     sensor's power during every receive window. In this mode the wake-up
 *     direction alternates between attempts, because the idle level cannot
 *     be measured with the own driver enabled. */
#define IOL_PHY_EN_ALWAYS_HIGH 0

#define IOL_PHY_EN_ENABLE_US 10u   /* driver enable delay (datasheet typ 4 us) */
#define IOL_PHY_EN_DISABLE_US 10u /* driver release delay (datasheet typ 4 us) */

#define IOL_WAKE_PULSE_US   95u     /* WURQ pulse width: spec min is 80us,*/
                                /* official master sends 81.5us; our */
                                /* decoded pulse measured 78.8us, so */
                                /* keep a safe margin below tWU2.    */
#define IOL_WAKE_PREBIAS_US 1000u    /* pre-bias C/Q HIGH before the pulse  */
#define IOL_WAKE_SETTLE_US  600u   /* official master: first M-seq ~543us */
#define IOL_BYTE_TIMEOUT_MS 20u    /* per-transaction reply timeout @COM3   */
#define IOL_SLOW_TIMEOUT_MS 100u   /* reply timeout for COM1 probes        */
#define IOL_MAX_FRAME      64u     /* max M-sequence size on the wire      */
#define IOL_ISDU_MAX_RESP  64u
#define IOL_ISDU_MAX_POLL  32u     /* max response-poll M-sequences       */

/* MC octet fields */
#define IOL_MC_RW_READ     0x80u
#define IOL_MC_CH_PROCESS  0x00u
#define IOL_MC_CH_PAGE     0x20u
#define IOL_MC_CH_DIAG     0x40u
#define IOL_MC_CH_ISDU     0x60u
#define IOL_MC_ADDR_MASK   0x1Fu

/* CKT/CKS octet fields */
#define IOL_CKT_TYPE_0     0x00u
#define IOL_CKT_TYPE_1     0x40u
#define IOL_CKT_TYPE_2     0x80u
#define IOL_CKS_EVENT      0x80u
#define IOL_CKS_PD_INVALID 0x40u
#define IOL_CS_MASK         0x3Fu

/* Direct Parameter Page 1 addresses (Table B.1) */
#define IOL_DPP_MASTERCMD   0x00u
#define IOL_DPP_MINCYCLE    0x02u
#define IOL_DPP_MSEQCAP     0x03u
#define IOL_DPP_REVISION    0x04u
#define IOL_DPP_PDIN_DESC   0x05u
#define IOL_DPP_PDOUT_DESC  0x06u
#define IOL_DPP_VENDORID_HI 0x07u
#define IOL_DPP_VENDORID_LO 0x08u
#define IOL_DPP_DEVICEID_0 0x09u
#define IOL_DPP_DEVICEID_1 0x0Au
#define IOL_DPP_DEVICEID_2 0x0Bu

/* MasterCommand values (Table B.2) */
#define IOL_CMD_DEVICE_OPERATE 0x99u
#define IOL_CMD_FALLBACK       0x5Au

/* ISDU FlowCTRL values carried in the ISDU-channel MC address bits (Table 52) */
#define IOL_FLOWCTRL_START 0x10u
#define IOL_FLOWCTRL_IDLE  0x11u
#define IOL_FLOWCTRL_ABORT 0x1Fu
#define IOL_FLOWCTRL_COUNT_MASK 0x0Fu

/* ISDU I-Service nibbles (Table A.12, 16-bit index + subindex forms) */
#define IOL_ISDU_ISVC_READ_16 0x0Bu

/* CKT type bits of a frame carry into the checksum with the cs bits zeroed */
#define IOL_CS_SEED 0x52u

/* ------------------------------------------------------------------------ */
/* Module state                                                              */
/* ------------------------------------------------------------------------ */
static iol_device_info_t iol_dev;          /* zeroed until established   */
static bool              iol_established = false;
static uint32_t          iol_cur_baud = 230400u;
static bool              iol_cq_idle_high = false; /* idle line level before last WURQ */
static swuart_result_t   iol_last_phy_err = SWUART_OK; /* result of the last M-sequence */
static swuart_result_t   iol_probe_err[3] = {SWUART_OK, SWUART_OK, SWUART_OK}; /* per-baud probe result */

/* ------------------------------------------------------------------------ */
/* Low level helpers                                                        */
/* ------------------------------------------------------------------------ */

/** Microsecond delay via the DWT cycle counter. */
static void iol_delay_us(uint32_t us)
{
    uint32_t start  = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - start) < cycles)
    {
        /* busy wait */
    }
}

/**
 * TIOL112 EN control: EN high enables the C/Q driver (transmit / wake-up),
 * EN low releases the line (Hi-Z) so the device can reply.
 * No-ops while EN is still hard-tied high (IOL_PHY_EN_CONTROLLED = 0).
 */
static void iol_phy_en(bool on)
{
#if IOL_PHY_EN_ALWAYS_HIGH
    (void)on; /* EN held permanently high (IOL_PHY_EN_ALWAYS_HIGH = 1) */
#elif IOL_PHY_EN_CONTROLLED
    HAL_GPIO_WritePin(IOL_PHY_EN_GPIO_PORT, IOL_PHY_EN_PIN,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    iol_delay_us(on ? IOL_PHY_EN_ENABLE_US : IOL_PHY_EN_DISABLE_US);
#else
    (void)on;
#endif
}

/** Configure the EN GPIO as push-pull output. */
static void iol_phy_en_init(void)
{
#if IOL_PHY_EN_CONTROLLED || IOL_PHY_EN_ALWAYS_HIGH
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin   = IOL_PHY_EN_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
#if IOL_PHY_EN_ALWAYS_HIGH
    HAL_GPIO_WritePin(IOL_PHY_EN_GPIO_PORT, IOL_PHY_EN_PIN, GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(IOL_PHY_EN_GPIO_PORT, IOL_PHY_EN_PIN, GPIO_PIN_RESET);
#endif
    HAL_GPIO_Init(IOL_PHY_EN_GPIO_PORT, &gpio);
#endif
}

/** A.1.6 checksum: seed 0x52, XOR all octets, compress 8 -> 6 bits. */
static uint8_t iol_checksum6(const uint8_t *octets, uint32_t len)
{
    uint8_t ck = IOL_CS_SEED;

    for (uint32_t i = 0u; i < len; i++)
    {
        ck ^= octets[i];
    }

    uint8_t b0 = (uint8_t)(ck & 0x01u);
    uint8_t b1 = (uint8_t)((ck >> 1) & 0x01u);
    uint8_t b2 = (uint8_t)((ck >> 2) & 0x01u);
    uint8_t b3 = (uint8_t)((ck >> 3) & 0x01u);
    uint8_t b4 = (uint8_t)((ck >> 4) & 0x01u);
    uint8_t b5 = (uint8_t)((ck >> 5) & 0x01u);
    uint8_t b6 = (uint8_t)((ck >> 6) & 0x01u);
    uint8_t b7 = (uint8_t)((ck >> 7) & 0x01u);

    return (uint8_t)(((b7 ^ b5 ^ b3 ^ b1) << 5) |
                     ((b6 ^ b4 ^ b2 ^ b0) << 4) |
                     ((b7 ^ b6) << 3) |
                     ((b5 ^ b4) << 2) |
                     ((b3 ^ b2) << 1) |
                     (b1 ^ b0));
}

/** Switch the COM rate of the software UART. */
static iol_result_t iol_set_baud(uint32_t baud)
{
    swuart_set_baud(baud);
    iol_cur_baud = baud;
    return IOL_OK;
}

/** Decide the reply timeout depending on the active baud rate. */
static uint32_t iol_reply_timeout_ms(void)
{
    return (iol_cur_baud <= 9600u) ? IOL_SLOW_TIMEOUT_MS
                                   : IOL_BYTE_TIMEOUT_MS;
}

/**
 * Blocking M-sequence transaction:
 *   1. enable the C/Q driver (EN high)
 *   2. transmit the master frame (gapless, interrupts disabled)
 *   3. release the driver (EN low) so the device can reply
 *   4. receive the expected number of reply octets
 * Reply checksum is NOT verified here.
 * @return true when the full reply arrived.
 */
static bool iol_transact(const uint8_t *tx, uint16_t tx_len,
                         uint8_t *rx, uint16_t rx_len)
{
    iol_last_phy_err = SWUART_OK;

    iol_phy_en(true); /* driver on for the master message */

    swuart_result_t sres = swuart_send(tx, tx_len);
    if (sres != SWUART_OK)
    {
        iol_last_phy_err = sres;
        iol_phy_en(false);
        return false;
    }

    iol_phy_en(false); /* release the line for the device reply */

    if (rx_len == 0u)
    {
        return true;
    }

    sres = swuart_recv(rx, rx_len, iol_reply_timeout_ms());
    iol_last_phy_err = sres; /* OK / TIMEOUT / PARITY / FRAMING */
    return sres == SWUART_OK;
}

/**
 * Verify the A.1.6 checksum of a complete device reply (last octet = CKS).
 * @return true when the checksum matches.
 */
static bool iol_reply_checksum_ok(const uint8_t *rx, uint32_t len_with_cks)
{
    uint8_t ck = IOL_CS_SEED;

    for (uint32_t i = 0u; i < len_with_cks - 1u; i++)
    {
        ck ^= rx[i];
    }
    ck ^= (uint8_t)(rx[len_with_cks - 1u] & 0xC0u); /* CKS flags only */

    uint8_t b0 = (uint8_t)(ck & 0x01u);
    uint8_t b1 = (uint8_t)((ck >> 1) & 0x01u);
    uint8_t b2 = (uint8_t)((ck >> 2) & 0x01u);
    uint8_t b3 = (uint8_t)((ck >> 3) & 0x01u);
    uint8_t b4 = (uint8_t)((ck >> 4) & 0x01u);
    uint8_t b5 = (uint8_t)((ck >> 5) & 0x01u);
    uint8_t b6 = (uint8_t)((ck >> 6) & 0x01u);
    uint8_t b7 = (uint8_t)((ck >> 7) & 0x01u);

    uint8_t cs = (uint8_t)(((b7 ^ b5 ^ b3 ^ b1) << 5) |
                           ((b6 ^ b4 ^ b2 ^ b0) << 4) |
                           ((b7 ^ b6) << 3) |
                           ((b5 ^ b4) << 2) |
                           ((b3 ^ b2) << 1) |
                           (b1 ^ b0));

    return cs == (uint8_t)(rx[len_with_cks - 1u] & IOL_CS_MASK);
}

/**
 * Compute and fill the CKT checksum field of a master frame:
 * checksum over all octets with the CKT checksum bits (bits 0-5) zeroed.
 */
static void iol_fill_ckt(uint8_t *tx, uint16_t tx_len)
{
    uint8_t ckt = tx[1];
    uint8_t cs;

    tx[1] = (uint8_t)(ckt & 0xC0u); /* type bits only */
    cs = iol_checksum6(tx, tx_len);
    tx[1] = (uint8_t)(ckt | cs);
}

/* ------------------------------------------------------------------------ */
/* Public API                                                               */
/* ------------------------------------------------------------------------ */

void iolink_master_attach(UART_HandleTypeDef *huart)
{
    (void)huart; /* the bit-banged PoC uses the fixed PA2/PA3 pins below */

    swuart_init(IOL_TX_GPIO_PORT, IOL_TX_PIN,
                IOL_RX_GPIO_PORT, IOL_RX_PIN,
                (IOL_PHY_INVERTED != 0), 230400u);
    iol_phy_en_init();
    iol_phy_en(false);
}


void iolink_master_wake(void)
{
    /*
     * WURQ, replica of the official USB master (capture 20261217-0009):
     * pre-bias C/Q HIGH with the own driver, sink the line LOW for ~85 us
     * (official: 81.5 us), then HOLD the line HIGH again through the settle
     * time (official: high for ~543 us until the first M-sequence).
     * Holding the high level after the pulse is essential: the device wake
     * detector requires the anomaly to END inside its recognition window
     * (TIOL112: tWU1..tWU2 ~60..100 us). Releasing the driver right after
     * the pulse stretches the low period to 600+ us and the wake-up is
     * discarded as a transient/fault.
     * Odd attempts keep the alternative direction (source pulse from the
     * released low line) as a fallback.
     */
    static uint32_t wake_n = 0u;
    bool sink_pulse = ((wake_n & 1u) == 0u); /* alternate the direction */
    wake_n++;

    iol_phy_en(true);                    /* driver on (EN high)              */

    if (sink_pulse)
    {
        swuart_drive_line_high();          /* high-side: C/Q pulled to L+      */
        iol_delay_us(IOL_WAKE_PREBIAS_US); /* defined high idle level          */

        swuart_drive_line_low();           /* 500 mA master sink pulse         */
        iol_delay_us(IOL_WAKE_PULSE_US);   /* 85 us: inside the tWU window     */

        swuart_release_to_idle();          /* line back to the HIGH level      */
        iol_delay_us(IOL_WAKE_SETTLE_US);  /* HOLD HIGH until the first probe  */
    }
    else
    {
        swuart_drive_line_high();          /* 500 mA source pulse LOW -> HIGH  */
        iol_delay_us(IOL_WAKE_PULSE_US);   /* 85 us: inside the tWU window     */

        swuart_release_to_idle();          /* line falls back when released    */
        iol_phy_en(false);                /* Hi-Z while the device wakes up   */
        iol_delay_us(IOL_WAKE_SETTLE_US);
        iol_cq_idle_high = swuart_line_level(); /* a woken device holds C/Q HIGH */
        return;
    }

    iol_phy_en(false);                   /* Hi-Z for the probe M-sequences    */
    iol_delay_us(50u);                   /* let the released line level settle */
    iol_cq_idle_high = swuart_line_level(); /* diagnostic: device-driven HIGH?  */
}


/**
 * Type_0 read on the page channel (used for the startup probe and the
 * Direct Parameter Page 1 readout in STARTUP/PREOPERATE).
 */
static iol_result_t iol_page_read(uint8_t addr, uint8_t *out)
{
    uint8_t tx[2];
    uint8_t rx[2];

    tx[0] = (uint8_t)(IOL_MC_RW_READ | IOL_MC_CH_PAGE | (addr & IOL_MC_ADDR_MASK));
    tx[1] = IOL_CKT_TYPE_0;
    iol_fill_ckt(tx, 2u);

    if (!iol_transact(tx, 2u, rx, 2u))
    {
        return IOL_ERR_TIMEOUT;
    }
    if (!iol_reply_checksum_ok(rx, 2u))
    {
        return IOL_ERR_CHECKSUM;
    }
    *out = rx[0];
    return IOL_OK;
}

/** Type_0 write on the page channel (MasterCommand, e.g. DeviceOperate 0x99). */
static iol_result_t iol_page_write(uint8_t addr, uint8_t val)
{
    uint8_t tx[3];
    uint8_t rx[1];

    tx[0] = (uint8_t)(IOL_MC_CH_PAGE | (addr & IOL_MC_ADDR_MASK)); /* write */
    tx[1] = IOL_CKT_TYPE_0;
    tx[2] = val;
    iol_fill_ckt(tx, 3u);

    if (!iol_transact(tx, 3u, rx, 1u))
    {
        return IOL_ERR_TIMEOUT;
    }
    if (!iol_reply_checksum_ok(rx, 1u))
    {
        return IOL_ERR_CHECKSUM;
    }
    return IOL_OK;
}

/** Table B.6: decode a PD descriptor octet into an octet count. */
static uint8_t iol_decode_pd_descriptor(uint8_t desc)
{
    uint8_t length = (uint8_t)(desc & 0x1Fu);

    if ((desc & 0x80u) != 0u)      /* BYTE = 1: length in octets, n -> n+1 */
    {
        return (uint8_t)(length + 1u);
    }
    return (uint8_t)((length + 7u) / 8u); /* BYTE = 0: length in bits */
}

/** Figure B.2: decode the MinCycleTime octet into 100us units. */
static uint16_t iol_decode_min_cycle(uint8_t raw)
{
    uint8_t base = (uint8_t)((raw >> 6) & 0x03u);
    uint8_t mult = (uint8_t)(raw & 0x3Fu);

    switch (base)
    {
        case 0u: return mult;                    /* 0.1 ms base      */
        case 1u: return (uint16_t)(64u + 4u * mult);  /* 0.4 ms, +6.4 ms */
        case 2u: return (uint16_t)(320u + 16u * mult); /* 1.6 ms, +32 ms  */
        default: return raw;
    }
}

/**
 * Table A.10: map the OPERATE M-sequence capability code (DPP1 octet 0x03
 * bits 3..1) to CKT type bits and the OD octet count per M-sequence.
 * @return IOL_ERR_UNSUPPORTED for the legacy interleaved TYPE_1_1.
 */
static iol_result_t iol_derive_mseq_type(void)
{
    uint8_t code = (uint8_t)((iol_dev.mseq_capability >> 1) & 0x07u);

    switch (code)
    {
        case 0u: /* TYPE_2_x when PD is present, TYPE_0 otherwise */
            iol_dev.ckt_type = ((iol_dev.pd_in_len > 0u) || (iol_dev.pd_out_len > 0u))
                                   ? IOL_CKT_TYPE_2
                                   : IOL_CKT_TYPE_0;
            iol_dev.od_len = 1u;
            return IOL_OK;
        case 1u: /* TYPE_1_2 / TYPE_1_1 */
            iol_dev.ckt_type = IOL_CKT_TYPE_1;
            iol_dev.od_len   = 2u;
            return IOL_OK;
        case 4u: iol_dev.ckt_type = IOL_CKT_TYPE_2; iol_dev.od_len = 1u;  return IOL_OK;
        case 5u: /* ENA36IL (DPP1 0x03 = 0x2B): OD(1) + PD-in(12) + CKS    */
            iol_dev.ckt_type = IOL_CKT_TYPE_2; iol_dev.od_len = 1u;  return IOL_OK;
        case 6u: iol_dev.ckt_type = IOL_CKT_TYPE_2; iol_dev.od_len = 8u;  return IOL_OK;
        case 7u: iol_dev.ckt_type = IOL_CKT_TYPE_2; iol_dev.od_len = 32u; return IOL_OK;
        default:
            return IOL_ERR_UNSUPPORTED;
    }
}

/** Human-readable result of a software-UART transaction. */
static const char *iol_phy_err_str(swuart_result_t r)
{
    switch (r)
    {
        case SWUART_OK:          return "OK";
        case SWUART_ERR_TIMEOUT: return "TIMEOUT";
        case SWUART_ERR_PARITY:  return "PARITY";
        case SWUART_ERR_FRAMING: return "FRAMING";
        default:                return "SEND";
    }
}

/** Human-readable result of the last M-sequence on the wire (app logging). */
const char *iolink_master_last_phy_error(void)
{
    return iol_phy_err_str(iol_last_phy_err);
}

/** Per-baud results of the probes of the last establish attempt. */
const char *iolink_master_probe_report(void)
{
    static char buf[64];
    static const char *const name[3] = {"COM3", "COM2", "COM1"};
    uint32_t n = 0u;

    buf[0] = '\0';
    for (uint32_t i = 0u; i < 3u; i++)
    {
        int w = snprintf(&buf[n], sizeof(buf) - (size_t)n, "%s:%s ",
                         name[i], iol_phy_err_str(iol_probe_err[i]));
        if (w > 0)
        {
            n += (uint32_t)w;
            if (n >= sizeof(buf) - 1u)
            {
                break;
            }
        }
    }
    return buf;
}

iol_result_t iolink_master_establish(iol_device_info_t *info)
{
    static const uint32_t bauds[3] = { 230400u, 38400u, 4800u };
    uint8_t  page[16];
    bool     com_found = false;
    uint32_t baud = 0u;
    iol_result_t res;

    iol_established = false;

    for (uint32_t attempt = 0u; (attempt < 3u) && !com_found; attempt++)
    {
        iolink_master_wake();

        for (uint32_t b = 0u; b < 3u; b++)
        {
            if (iol_set_baud(bauds[b]) != IOL_OK)
            {
                continue;
            }
            /* Startup probe: page read of MinCycleTime (Table B.3).
             * Retry a couple of times: the device may need a moment to
             * switch from SIO to COM mode after the wake-up. */
            for (uint32_t probe = 0u; probe < 3u; probe++)
            {
                res = iol_page_read(IOL_DPP_MINCYCLE, &page[IOL_DPP_MINCYCLE]);
                iol_probe_err[b] = iol_last_phy_err;
                if (res == IOL_OK)
                {
                    com_found = true;
                    baud      = bauds[b];
                    break;
                }
                iol_delay_us(10000u); /* 10 ms between probes */
            }
            if (com_found)
            {
                break;
            }
        }
    }

    if (!com_found)
    {
        return IOL_ERR_TIMEOUT;
    }

    /* Read the rest of Direct Parameter Page 1 (0x03 .. 0x0B) */
    for (uint8_t addr = IOL_DPP_MSEQCAP; addr <= IOL_DPP_DEVICEID_2; addr++)
    {
        res = iol_page_read(addr, &page[addr]);
        if (res != IOL_OK)
        {
            return res;
        }
    }

    memset(&iol_dev, 0, sizeof(iol_dev));
    iol_dev.min_cycle_raw     = page[IOL_DPP_MINCYCLE];
    iol_dev.min_cycle_100us   = iol_decode_min_cycle(page[IOL_DPP_MINCYCLE]);
    iol_dev.mseq_capability   = page[IOL_DPP_MSEQCAP];
    iol_dev.isdu_supported    = ((page[IOL_DPP_MSEQCAP] & 0x01u) != 0u);
    iol_dev.operate_mseq_code = (uint8_t)((page[IOL_DPP_MSEQCAP] >> 1) & 0x07u);
    iol_dev.revision_id       = page[IOL_DPP_REVISION];
    iol_dev.pd_in_len         = iol_decode_pd_descriptor(page[IOL_DPP_PDIN_DESC]);
    iol_dev.pd_out_len        = iol_decode_pd_descriptor(page[IOL_DPP_PDOUT_DESC]);
    iol_dev.vendor_id         = (uint16_t)(((uint16_t)page[IOL_DPP_VENDORID_HI] << 8) |
                                            page[IOL_DPP_VENDORID_LO]);
    iol_dev.device_id         = ((uint32_t)page[IOL_DPP_DEVICEID_0] << 16) |
                                ((uint32_t)page[IOL_DPP_DEVICEID_1] << 8) |
                                (uint32_t)page[IOL_DPP_DEVICEID_2];
    iol_dev.baud              = baud;

    if ((iol_dev.pd_in_len > 32u) || (iol_dev.pd_out_len > 32u) ||
        ((iol_dev.pd_in_len + iol_dev.od_len + 1u) > IOL_MAX_FRAME))
    {
        return IOL_ERR_UNSUPPORTED;
    }

    res = iol_derive_mseq_type();
    if (res != IOL_OK)
    {
        return res;
    }

    /* Switch the device to OPERATE (Table B.2 MasterCommand, PDOUT invalid) */
    res = iol_page_write(IOL_DPP_MASTERCMD, IOL_CMD_DEVICE_OPERATE);
    if (res != IOL_OK)
    {
        return res;
    }

    iol_established = true;

    if (info != NULL)
    {
        memcpy(info, &iol_dev, sizeof(*info));
    }
    return IOL_OK;
}

iol_result_t iolink_master_cycle(uint8_t *pd_in, uint8_t *cks_flags)
{
    uint8_t  tx[IOL_MAX_FRAME];
    uint8_t  rx[IOL_MAX_FRAME];
    uint16_t rx_len;
    uint16_t tx_len;

    if (!iol_established)
    {
        return IOL_ERR_STATE;
    }

    rx_len = (uint16_t)(iol_dev.od_len + iol_dev.pd_in_len + 1u);

    /* Cyclic PD read on the process-data channel. OPERATE M-sequences
     * always carry the PD-out octets (this device: 1, DPP1 0x06 = 0x08). */
    tx_len = (uint16_t)(2u + iol_dev.pd_out_len);
    tx[0] = (uint8_t)(IOL_MC_RW_READ | IOL_MC_CH_PROCESS | 0x00u);
    tx[1] = iol_dev.ckt_type;
    memset(&tx[2], 0, iol_dev.pd_out_len); /* zero DataOUT octets */
    iol_fill_ckt(tx, tx_len);

    if (!iol_transact(tx, tx_len, rx, rx_len))
    {
        return IOL_ERR_TIMEOUT;
    }
    if (!iol_reply_checksum_ok(rx, rx_len))
    {
        return IOL_ERR_CHECKSUM;
    }

    if (cks_flags != NULL)
    {
        *cks_flags = rx[rx_len - 1u];
    }
    if (pd_in != NULL)
    {
        memcpy(pd_in, &rx[iol_dev.od_len], iol_dev.pd_in_len);
    }
    return IOL_OK;
}

/** Plain XOR over the ISDU octet stream (A.5.6 CHKPDU). */
static uint8_t iol_isdu_chkpdu(const uint8_t *data, uint32_t len)
{
    uint8_t chk = 0u;
    for (uint32_t i = 0u; i < len; i++)
    {
        chk ^= data[i];
    }
    return chk;
}

iol_result_t iolink_master_isdu_read(uint16_t index, uint8_t subindex,
                                     uint8_t *data, uint8_t *inout_len,
                                     uint16_t *isdu_error)
{
    uint8_t  req[8];                       /* read request stream            */
    uint8_t  resp[IOL_ISDU_MAX_RESP];
    uint8_t  tx[IOL_MAX_FRAME];
    uint8_t  rx[IOL_MAX_FRAME];
    uint16_t rlen;
    uint16_t rx_read_len;
    uint16_t req_len = 5u;
    uint16_t pos = 0u;
    uint8_t  fc = IOL_FLOWCTRL_START;
    bool     started = false;
    uint16_t resp_len = 0u;
    uint16_t expected = 0u;

    if (!iol_established)
    {
        return IOL_ERR_STATE;
    }
    if ((data == NULL) || (inout_len == NULL) || (*inout_len == 0u))
    {
        return IOL_ERR_PARAM;
    }
    if (!iol_dev.isdu_supported)
    {
        return IOL_ERR_UNSUPPORTED;
    }

    rx_read_len = (uint16_t)(iol_dev.od_len + iol_dev.pd_in_len + 1u);

    /* --- Request: {I-Service|Length, IndexHi, IndexLo, Subindex, CHKPDU} -- */
    req[0] = (uint8_t)((IOL_ISDU_ISVC_READ_16 << 4) | (req_len & 0x0Fu));
    req[1] = (uint8_t)(index >> 8);
    req[2] = (uint8_t)(index & 0xFFu);
    req[3] = subindex;
    req[4] = iol_isdu_chkpdu(req, req_len - 1u);

    /* Send the request as ISDU-channel write M-sequences (Table 52):
     * first with FlowCTRL = START, then COUNT 1..15 (wrap 0). */
    while (pos < req_len)
    {
        uint8_t n = (uint8_t)((iol_dev.od_len < (uint8_t)(req_len - pos))
                                  ? iol_dev.od_len
                                  : (uint8_t)(req_len - pos));

        tx[0] = (uint8_t)(IOL_MC_CH_ISDU | fc); /* write */
        tx[1] = iol_dev.ckt_type;
        memset(&tx[2], 0, (uint32_t)iol_dev.pd_out_len + iol_dev.od_len);
        memcpy(&tx[2 + iol_dev.pd_out_len], &req[pos], n);
        iol_fill_ckt(tx, (uint16_t)(2u + iol_dev.pd_out_len + iol_dev.od_len));

        rlen = rx_read_len; /* OPERATE reply is always [OD][PD-in][CKS] */
        if (!iol_transact(tx, (uint16_t)(2u + iol_dev.pd_out_len + iol_dev.od_len), rx, rlen))
        {
            return IOL_ERR_TIMEOUT;
        }
        if (!iol_reply_checksum_ok(rx, rlen))
        {
            return IOL_ERR_CHECKSUM;
        }

        pos = (uint16_t)(pos + iol_dev.od_len);
        fc  = (fc == IOL_FLOWCTRL_START) ? 1u
                                         : (uint8_t)((fc + 1u) & IOL_FLOWCTRL_COUNT_MASK);
    }

    /* --- Response: ISDU-channel read M-sequences ------------------------- */
    fc = IOL_FLOWCTRL_START;
    for (uint32_t poll = 0u; poll < IOL_ISDU_MAX_POLL; poll++)
    {
        tx[0] = (uint8_t)(IOL_MC_RW_READ | IOL_MC_CH_ISDU | fc);
        tx[1] = iol_dev.ckt_type;
        memset(&tx[2], 0, iol_dev.pd_out_len);
        iol_fill_ckt(tx, (uint16_t)(2u + iol_dev.pd_out_len));

        if (!iol_transact(tx, (uint16_t)(2u + iol_dev.pd_out_len), rx, rx_read_len))
        {
            return IOL_ERR_TIMEOUT;
        }
        if (!iol_reply_checksum_ok(rx, rx_read_len))
        {
            return IOL_ERR_CHECKSUM;
        }

        /* OD octets of the reply carry the ISDU response stream */
        for (uint8_t i = 0u; i < iol_dev.od_len; i++)
        {
            uint8_t octet = rx[i];

            if (!started)
            {
                if ((octet == 0x00u) || (octet == 0x01u))
                {
                    continue; /* 0x00 = no service, 0x01 = busy */
                }
                started  = true;
                resp_len = 0u;
                expected = 0u;
            }

            if (resp_len >= IOL_ISDU_MAX_RESP)
            {
                return IOL_ERR_CHECKSUM;
            }
            resp[resp_len++] = octet;

            if (expected == 0u)
            {
                uint8_t nib = (uint8_t)(resp[0] & 0x0Fu);
                if (nib >= 2u)
                {
                    expected = nib;
                }
                else if (nib == 1u) /* ExtLength octet follows */
                {
                    if (resp_len < 2u)
                    {
                        continue;
                    }
                    expected = resp[1];
                }
                else
                {
                    return IOL_ERR_CHECKSUM;
                }
            }

            if (resp_len >= expected)
            {
                goto response_complete;
            }
        }

        /* Table 52: keep polling with START until the response starts,
         * then fetch the remaining octets with COUNT 1..15 (wrap 0). */
        if (started)
        {
            fc = (fc == IOL_FLOWCTRL_START) ? 1u
                                            : (uint8_t)((fc + 1u) & IOL_FLOWCTRL_COUNT_MASK);
        }
    }
    return IOL_ERR_TIMEOUT;

response_complete:
    /* A.5.6: CHKPDU = XOR over the complete stream (CHKPDU included) == 0 */
    if (iol_isdu_chkpdu(resp, expected) != 0u)
    {
        return IOL_ERR_CHECKSUM;
    }

    /* Terminate the service: one ISDU read with FlowCTRL IDLE (Table 53 T8) */
    {
        tx[0] = (uint8_t)(IOL_MC_RW_READ | IOL_MC_CH_ISDU | IOL_FLOWCTRL_IDLE);
        tx[1] = iol_dev.ckt_type;
        memset(&tx[2], 0, iol_dev.pd_out_len);
        iol_fill_ckt(tx, (uint16_t)(2u + iol_dev.pd_out_len));
        (void)iol_transact(tx, (uint16_t)(2u + iol_dev.pd_out_len), rx, rx_read_len);
    }

    /* Decode the response header (Table A.13) */
    {
        uint8_t service = (uint8_t)(resp[0] >> 4);

        if ((service == 0x4u) || (service == 0xCu)) /* negative response */
        {
            if ((isdu_error != NULL) && (expected >= 4u))
            {
                *isdu_error = (uint16_t)(((uint16_t)resp[1] << 8) | resp[2]);
            }
            return IOL_ERR_PARAM;
        }

        uint16_t payload_start = ((resp[0] & 0x0Fu) == 0x01u) ? 2u : 1u;
        uint16_t payload_len   = (uint16_t)(expected - payload_start - 1u);

        if (payload_len > (uint16_t)*inout_len)
        {
            payload_len = (uint16_t)*inout_len;
        }
        memcpy(data, &resp[payload_start], payload_len);
        *inout_len = (uint8_t)payload_len;
    }
    return IOL_OK;
}

bool iolink_master_cq_idle_high(void)
{
    return iol_cq_idle_high;
}

const iol_device_info_t *iolink_master_info(void)
{
    return &iol_dev;
}

uint32_t iolink_master_min_cycle_ms(void)
{
    uint32_t ms = (iol_dev.min_cycle_100us + 9u) / 10u; /* round up */
    return (ms < 2u) ? 2u : ms;
}
