# Bit-banged PoC (branch bitbang-poc)

This branch replaces the USART2 hardware path with a **software UART**
(`Core/Src/iolink_swuart.c`) that compensates the TIOL112's level-inverted
digital interface **in firmware**, so the sensor can be brought up without
adding inverter gates (see HARDWARE_NOTES.md for why they are needed for the
hardware solution).

## What changed

| File | Change |
|---|---|
| `Core/Inc/iolink_swuart.h`, `Core/Src/iolink_swuart.c` | NEW: bit-banged 11-bit IO-Link UART (1 start, 8 data, even parity, 1 stop) paced by the DWT cycle counter, with a transceiver-inversion mode |
| `Core/Src/iolink_master.c` | Low-level layer swapped: `swuart_send/swuart_recv` instead of HAL UART, wake pulse driven via the software UART (inversion-aware). **All IO-Link protocol logic is unchanged** |

No changes to `main.c`, `iolink_app.c` or the IOC are needed: the pins
(PA2 = TIOL112 TX, PA3 = TIOL112 RX) and the `iolink_master_attach()`
signature are unchanged; USART2 is simply no longer used by the master.

## How the inversion is handled

TIOL112 (datasheet Tables 8-2 / 8-3): TX pin low = C/Q high, C/Q high = RX
pin low. The software UART drives and samples the GPIO pins in the inverted
domain (`IOL_PHY_INVERTED 1`), so the C/Q line itself is spec-conformant:
**idle HIGH, start bit LOW, even parity**. If you later add the hardware
inverter gates, set `IOL_PHY_INVERTED 0`.

Timing: interrupts are disabled per frame; at COM3 a complete M-sequence
exchange is well under 1 ms, so this is fine for a PoC. The DWT cycle counter
paces each bit (417 cycles/bit at 96 MHz), with mid-bit RX sampling and
stop-bit/parity verification.

## Setup and expectations

1. Build and flash the `bitbang-poc` branch as usual (STM32CubeIDE).
2. Wire the sensor as before (L+, L-, C/Q through the TIOL112, ILIM_ADJ
   resistor <= 5 kOhm to L- for the wake-up current sink).
3. Scope the C/Q line at the M12 connector with **normal (non-inverted)**
   decoder polarity. You should now see:
   * the line idling HIGH (~24 V),
   * the wake-up pulse pulling it LOW for 500 us,
   * probes `A2 00` at 230400 8E1 and, hopefully, 2-octet replies.
4. The debug console (UART4, 115200) prints the establish result, VendorID /
   DeviceID, the serial number (ISDU index 0x0015) and then the position
   register every 100 ms.

## EN pin handling

The TIOL112 EN pin is wired to **PAN_SENSOR_EN (PB14)**, so it is under
firmware control: `iol_transact()` drives EN high only while transmitting
(and during the wake-up pulse) and releases it (low, Hi-Z) while waiting for
the sensor's reply. No hardware change needed.

The `HAL_GPIO_WritePin(PAN_SENSOR_EN...)` call in main.c ("USER CODE BEGIN 2")
is now redundant - `iolink_master_attach()` takes ownership of the pin - but
harmless, since it runs before `iolink_app_init()`. It can be deleted.

## Troubleshooting

* **Still no reply at all**: verify with the scope that the C/Q line now
  idles HIGH and that the frames have normal polarity. If not, check the
  wiring of TX/RX (TX must go to the TIOL112 TX pin, RX to the RX pin).
* **Parity/framing errors on replies**: likely the EN contention above.
* **Timing drift at COM3**: this build assumes SystemCoreClock = 96 MHz as
  configured in the IOC; the DWT-based bit time adapts automatically via
  `SystemCoreClock`, but the clock config must not change at runtime.

## Capture analysis (20261217-0003 / 0004)

The 0004 capture (extended UART, NON-inverted) proves the bit-banged port:

* the wake-up pulse is a clean 500 us LOW on C/Q,
* the startup probe decodes as `A2` with correct EVEN parity (parity check = 1),
* the 2 ms settle and the 10 ms inter-probe gaps show as BREAK conditions.

The line is LOW during every released-driver window -> the sensor does NOT
hold C/Q high. IO-Link defines the wake-up as driving the line to the
opposite of its present state: if the sensor's SIO output idles LOW, the
master must SOURCE current (pull the line HIGH) instead of sinking. The
firmware now samples the idle level before each wake-up and generates the
pulse in the correct direction; the debug console prints
`C/Q idle level: HIGH/LOW` with every establish failure.

Checklist if it still fails:

1. What does the console print for the idle level?
   * LOW + no reply after this update -> verify the sensor is actually
     powered and connected (24 V on L+/L- at the M12, sensor LED on).
     Scope C/Q with only the sensor powered: a healthy sensor in SIO mode
     drives the line (high or low), a floating line means no connection.
   * HIGH + no reply -> the wake pulse was in the right direction; compare
     against a working io-link-master02-USB capture of the same sensor.
2. ILIM_ADJ: now 4.7 kOhm to L- (<= 5 kOhm = master mode, 500 mA wake sink).
