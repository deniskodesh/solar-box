# Solar Power Splitter Controller

A smart relay controller for a dual-panel solar setup, built on an ESP32-S3
with a touchscreen UI, live power monitoring, SD card logging, and a Wi-Fi
web dashboard.

Two 120W solar panels feed a common input. The controller measures power
via an INA226 sensor and an external shunt, and switches two relays:

- **Relay A** — priority load, always ON in Auto mode.
- **Relay B** — secondary load, switched ON above a power threshold and OFF
  below it (hysteresis), either as a fixed wattage or dynamically as a
  percentage of the recent peak power.

![Wiring diagram](docs/images/wiring-diagram.svg)

## Features

- 2.8" touchscreen UI (LovyanGFX) — live power/voltage/current, power graph,
  relay status, calendar/power/energy history screens
- microSD logging (4-bit SDIO), CSV format, one file per day
- Wi-Fi access point with a mobile-friendly web dashboard:
  - **Live** — real-time power/voltage/current, relay status, 5-minute chart
  - **Settings** — mode, thresholds (fixed W or dynamic %), manual relay control
  - **Calendar / Power / Energy** — browse history, download any day's CSV log
  - **Debug** — live boot/sensor log, I2C bus scanner, remote reboot — all
    without a USB cable
- OTA firmware updates over Wi-Fi (`/update`)
- Tap the on-device graph for today's peak power, energy, and Relay B on-time
- Captive portal (auto-redirects phones to the dashboard on connect)
- Auto time sync from the browser (no RTC needed)

## Hardware

| Component | Notes |
|---|---|
| ESP32-S3 dev board | Hosyond / Sunton **ES3C28P**, 2.8" ILI9341 display, FT6336G touch (built in) |
| INA226 power monitor | e.g. CJMCU-226 breakout. **On-board shunt (R100) removed** — current is measured through an external shunt instead |
| External shunt | 50A / 75mV (i.e. 1.5 mΩ) |
| microSD card | FAT32, uses the board's built-in slot (4-bit SDIO) |
| 2× relay outputs | Relay A (priority) and Relay B (secondary), driven directly from GPIO |
| 2× 120W solar panels | Common input, feeding the shunt → controller → relays |
| ES8311 audio codec | Present on some board variants, **currently disabled** in firmware (`ENABLE_SOUND 0`) pending vendor confirmation of the pin mapping |

See [`docs/wiring.md`](docs/wiring.md) for the full pin table.

## Getting started

### 1. Arduino IDE setup

Install these libraries via Library Manager:

- **LovyanGFX** (lovyan03)
- **INA226** (Rob Tillaart)
- SD_MMC, WiFi, WebServer, DNSServer, Update — bundled with the ESP32 core

Board settings (Tools menu), important ones:

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module |
| Flash Size | **16MB (128Mb)** |
| Partition Scheme | **16M Flash (3MB APP/9.9MB FATFS)** — or any scheme with two OTA app slots. "No OTA" schemes will make `/update` fail. |
| USB CDC On Boot | Enabled (required, or Serial output stays silent) |

### 2. Files

- `firmware/solar_monitor.ino` — the main sketch
- `lgfx_config.h` — **board-specific LovyanGFX config, not included in this
  repo.** Copy your own next to the `.ino` file (must define the panel type,
  SPI pins, and touch controller for your board). See the
  [LovyanGFX docs](https://github.com/lovyan03/LovyanGFX) for examples
  matching ILI9341 + FT6336G boards.

### 3. First flash (USB, required once)

The first flash must be done over USB with a partition scheme that includes
two app slots — this is what makes OTA updates possible afterwards. See
[Partition scheme details](docs/troubleshooting.md#ota-update-fails-with-not-enough-space)
if you hit "not enough space" errors.

### 4. Connect

- Wi-Fi: **`solar-box`**, password **`12345678`**
- Dashboard: **http://192.168.4.1**
- Date/time is set automatically from your phone's browser when you open the
  dashboard; there's also an on-device setup screen with +/- buttons as a
  fallback if Wi-Fi hasn't connected yet.

### 5. Updating firmware later (OTA, no USB needed)

1. Arduino IDE → **Sketch → Export Compiled Binary**
2. Open **http://192.168.4.1/update**
3. Upload the `*.ino.bin` file (not `.merged.bin`, `.bootloader.bin`, or
   `.partitions.bin` — see [docs/troubleshooting.md](docs/troubleshooting.md)
   for what each exported file is for)
4. The board reboots automatically once flashing finishes

## Web dashboard API

All endpoints are served by the board itself at `192.168.4.1`, no
authentication (LAN-only, protected by the Wi-Fi password):

| Endpoint | Method | Purpose |
|---|---|---|
| `/` | GET | Dashboard (Live / Settings / Calendar / Power / Energy / Debug) |
| `/api/live` | GET | Current power/voltage/current, relay state, 5-min chart |
| `/api/status` | GET | Mode, thresholds, SD status, current time |
| `/api/settings` | POST | Update mode, thresholds, manual relay state |
| `/api/settime` | POST | Set device date/time from the browser |
| `/api/month` | GET | Which days of a month have a log (`?year=&month=`) |
| `/api/day` | GET | Aggregated stats + samples for one day (`?year=&month=&day=`) |
| `/api/download` | GET | Download a day's raw CSV log |
| `/api/log` | GET | Debug log buffer (last 40 lines) |
| `/api/reboot` | POST | Reboot the board |
| `/api/i2cscan` | POST | Re-scan the I2C bus, results go to the debug log |
| `/update` | GET/POST | OTA firmware upload page |

## Troubleshooting

See [docs/troubleshooting.md](docs/troubleshooting.md) — covers sensor not
found, 0W readings, OTA partition errors, and the I2C bus scanner.

## License

[MIT](LICENSE) — see file for details.
