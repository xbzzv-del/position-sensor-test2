# Hardware findings (why the sensor was not detected)

The PicoScope capture (20261217-0002.csv) proves the firmware sends the right
frames with the right timing (wake break, then the three baud probes with
MC = 0xA2 and correct even parity). The sensor never answers because of the
**TIOL112 digital interface polarity**, not the protocol.

## Root cause: the TIOL112 logic is level-inverted

Datasheet (SLLSFJ1D) Table 8-2 (Driver) and Table 8-3 (Receiver):

| EN | TX | C/Q |
|----|----|-----|
| L  | X  | Hi-Z (receive state) |
| H  | L  | H (sourcing) |
| H  | H  | L (sinking) |

| C/Q voltage | RX |
|-------------|-----|
| low  | H |
| high | L |

Both directions are inverted. With the STM32 USART2 wired **directly** (no
inverter) to the TIOL112 TX/RX:

* UART idle (high) -> C/Q pulled **LOW** at idle. IO-Link requires idle HIGH.
* Every frame is inverted on the line (start bit appears as a rising edge).
* The device reply arrives inverted at PA3, which the STM32F4 USART cannot
  decode (the F4 series has no TXINV/RXINV polarity-inversion bits; only
  G0/G4/L4+/H7 have them).

The PicoScope "extended UART" decoder was set to inverted polarity, which is
why the frames still decoded cleanly in the capture.

## Required hardware changes

1. **Add two inverter gates** (e.g. SN74LVC1G14, 74HC04):
   * one between **USART2_TX (PA2)** and the **TIOL112 TX** pin,
   * one between the **TIOL112 RX** pin and **USART2_RX (PA3)**.
   This restores the standard non-inverted line polarity: idle high, start bit low.

2. **Rewire EN to an MCU GPIO** (currently tied permanently high):
   * EN high only while transmitting / generating the wake-up pulse,
   * EN low (Hi-Z) so the sensor can drive the line during its reply.
   With EN tied high the master's push-pull driver fights the sensor's reply.
   EN also has a weak internal pull-down: never leave it floating.
   Then set `IOL_PHY_EN_CONTROLLED 1` and the port/pin in
   `Core/Src/iolink_master.c`.

3. **Check ILIM_ADJ**: for master mode (>= 500 mA wake-up current sink) it must
   be a **resistor <= 5 kOhm to L-** (or tied directly to L-/GND). A 10-110 kOhm
   resistor limits the sink to 35-300 mA and the P+F wake-up detector may not
   register the pulse.

## Verification after the hardware fix

Scope the C/Q line **at the M12 connector with normal (non-inverted) polarity**:
* line must idle HIGH (~24 V) whenever the master is not transmitting,
* the wake-up pulse must pull it LOW for >= 80 us,
* the first probe must be 0xA2 0x00 (COM3, 230400 8E1) and the sensor must
  answer with 2 octets.

Compare against a capture of the working io-link-master02-USB if in doubt.
