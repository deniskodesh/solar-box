# Wiring

## Display + touch

Built into the ESP32-S3 ES3C28P board. SPI pins for the ILI9341 panel and
the FT6336G touch controller are board-specific and configured in
`lgfx_config.h` (not included in this repo — copy your own next to the
sketch). Panel offset_rotation=3, touch offset_rotation=2 for the
confirmed-working orientation on this board.

## I2C bus (shared: touch controller + INA226)

| Signal | GPIO |
|---|---|
| SDA | GPIO16 |
| SCL | GPIO15 |

The FT6336G touch controller and the INA226 power monitor share this same
bus. Typical addresses seen on this board:

- `0x38` — FT6336G touch controller
- `0x40`–`0x4F` — INA226 (default `0x40`; exact address depends on the
  A0/A1 strapping on the breakout board)

## INA226 power monitor (e.g. CJMCU-226)

| INA226 pin | Connects to |
|---|---|
| VCC | **3.3V** — do not use 5V, it back-feeds 5V onto the I2C pull-ups and therefore onto the ESP32-S3's 3.3V-only GPIOs |
| GND | GND (common ground with the ESP32 and the panels) |
| SCL | GPIO15 |
| SDA | GPIO16 |
| ALE (Alert) | not connected — not used by the firmware |
| VBS | not connected |
| IN+ / IN− | external 50A/75mV shunt, in series with the solar panels' common input |

The on-board current-sense resistor (labeled **R100** on CJMCU-226 boards)
is desoldered, since current is measured through the external shunt instead
for a higher current range. `setMaxCurrentShunt(20.0, 0.0015)` in the
firmware assumes a 1.5 mΩ (50A/75mV) shunt — change this value if yours is
different.

## microSD card (built-in slot, 4-bit SDIO)

| Signal | GPIO |
|---|---|
| CLK | GPIO38 |
| CMD | GPIO40 |
| D0 | GPIO39 |
| D1 | GPIO41 |
| D2 | GPIO48 |
| D3 | GPIO47 |

Card must be formatted FAT32. Logs are written to `/logs/YYYY-MM-DD.csv`
with rows `epoch,powerW,busV,currentA`.

## Relays

| Signal | GPIO | Role |
|---|---|---|
| Relay A | GPIO2 | Priority load — always ON in Auto mode |
| Relay B | GPIO3 | Secondary load — ON above threshold, OFF below (hysteresis) |

## Power input

Two 120W solar panels feed a common input, through the external shunt (for
current measurement) and into the relay outputs. Relay A and Relay B each
switch a separate downstream load.

## ES8311 audio codec

Present on some board variants; wiring/pin mapping not yet confirmed by the
vendor (lcdwiki/goodtft), so audio is disabled in firmware
(`ENABLE_SOUND 0`). If you get vendor confirmation of the I2S pin mapping,
open an issue or PR.
