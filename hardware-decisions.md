# MQTT bridge – hardware decisions

_Last updated 2026-12-29_

## MCU
- **ESP32 DevKitV1 (original ESP32, WROOM-32).** Chosen over ESP8266, Xiao ESP32-S3 and Xiao ESP32-C6.
  - Dual core (Wi-Fi/lwIP on core 0, bridge on core 1), 520 KB SRAM, 3 UARTs.
  - Only option with an on-chip Ethernet MAC (RMII) – wired Ethernet possible later.
  - ESP8266 rejected: little free RAM, one full-duplex UART, few TCP connections (one-per-radio-client broker connections need several sockets).
  - C6 rejected: single core, Wi-Fi 6 / 802.15.4 not needed.
- Note: lwIP socket limit is a compile-time setting; precompiled Arduino-ESP32 needs a rebuild (e.g. Arduino as IDF component) to raise it.

## Radio
- **CC1101 driven directly from the ESP32 over SPI** (not via the Advent Lights PIC modem board).
- Module: **Ebyte E07-400M10S** (castellated, 14 × 20 mm, 1.27 mm pitch, 22 pads, IPEX or stamp-hole antenna) soldered to a carrier.
- Port `radio.c` register table from `Advent lights/E07/Radio.X` unchanged: 433.92 MHz, GFSK, 250 kBaud, 127 kHz dev, variable length (max 61), CRC on, GDO2 = 0x06 (sync → end of packet).
- Long preamble: STX with empty TX FIFO, wait preamble time (Advent Lights uses 300 ms vs receivers' 250 ms WOR interval), then write the FIFO.
- RX: wait for GDO2 end-of-packet before reading the FIFO (CC1101 errata SWRZ020 RX FIFO pointer issue).

### Wiring (VSPI)
Pin numbers per the Ebyte E07-400M10S datasheet (2021 CN edition; consistent with the E07-900M10S EN manual and the pin-compatible E22-400M22S). **Corrected 2026-11-28** – the earlier table had pins 10 and 13–19 off by one. Check against the Advent Lights KiCad footprint before wiring.

**GDO2/GDO0 swapped 2026-12-02** to match the board as built: GDO2 is on GPIO35 and GDO0 on GPIO34 (was planned the other way round). The pin numbers in the firmware are `RADIO_PIN_GDO2` / `RADIO_PIN_GDO0` in `radio.h`; the startup self-test checks them against the wiring.

| E07-400M10S pin | Signal | ESP32 |
|---|---|---|
| 18 | SCK | GPIO18 |
| 16 | MISO/GDO1 | GPIO19 |
| 17 | MOSI | GPIO23 |
| 19 | CSN | GPIO5 (+10k pull-up) |
| 14 | GDO2 | GPIO35 (input-only; end-of-packet interrupt) |
| 15 | GDO0 | GPIO34 (input-only; not used yet) |
| 9 | VCC | 3V3 (10 µF + 100 nF local) |
| 1–5, 11, 12, 20, 22 | GND | GND |
| 6, 7, 8, 10, 13 | NC | – |
| 21 | ANT | antenna (or use IPEX) |

### Carrier for 0.1" use
- No E07-specific 0.1" carrier found. The 14 mm module width rules out SOIC-16W adapters (≈10.3 mm lead span).
- Candidate off-the-shelf: **Chip Quik / Proto-Advantage IPC0169**, SOIC-44 (13.2 mm body) to DIP-44, 1.27 mm pitch, 0.6" DIP rows. SOP-44 parts are 13.3 mm body / 16.0 mm tip-to-tip, so the pads should straddle the module's castellations at ±7.0 mm. Datasheet does not define its A/B dimensions; check the drawing before ordering.
- Alternative: own carrier PCB from JLCPCB using the existing E07 KiCad footprint.

## Client antenna
- **Helical on the client boards** (decided 2026-12-29). The RF Solutions 433 MHz flexi adhesive antenna, tried at the desk with the helical disconnected, was no better, so the compact one stays. Good enough at the desk (−80 to −87 dBm, almost always 1 try).

## Expansion
- Further SPI radios share SCK/MOSI/MISO; each needs its own CS (with pull-up) plus its IRQ/BUSY/RESET lines as required.
- CC1101 CHIP_RDYn polling needs manual CS and `spi_device_acquire_bus()` on a shared bus.
