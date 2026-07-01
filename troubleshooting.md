# Troubleshooting

## Power always reads 0.0W / 0.00V / 0.00A

This means `readINA226()` isn't getting real data from the sensor. Work
through these in order using the **Debug** tab of the web dashboard
(`http://192.168.4.1` → Debug) — no USB cable needed:

### 1. Check the boot log

Look for one of these lines right after `[3] tft.init()... OK`:

```
[4] INA226 OK
```
or
```
[4] INA226 NOT FOUND (continuing anyway)
```

If you see `OK`, the sensor was found at boot but something else is wrong
(skip to step 4). If `NOT FOUND`, continue below.

### 2. Scan the I2C bus

Tap **Scan I2C bus** in the Debug tab (or check the automatic scan that
runs at every boot, right before the INA226 init attempt). You'll see one
of these outcomes:

- **`No devices found`** — the bus itself isn't working. Check:
  - INA226 **VCC** actually has voltage on it (measure with a multimeter
    directly on the sensor board, not just at the source) — should be 3.3V
  - **SDA/SCL are wired to the right GPIOs** (SDA→GPIO16, SCL→GPIO15) and
    not swapped
  - No broken/loose jumper wires — reflow solder joints if you desoldered
    the on-board shunt resistor (R100) recently; it sits close to the VCC
    pad on some CJMCU-226 boards and can lift a trace if overheated
  - **5V instead of 3.3V on VCC will pull the I2C pull-ups up to 5V**,
    which the ESP32-S3's 3.3V-only GPIOs are not rated for. If you
    accidentally powered the sensor from 5V, switch to 3.3V immediately —
    continuing on 5V risks degrading the GPIO pins over time.

- **Something found, but not in `0x40`–`0x4F`** — that's not your INA226.
  A genuine TI INA226 only ever answers in that range (set by the A0/A1
  address-select pins). An address like `0x38` is almost always the touch
  controller; other unexpected addresses (e.g. `0x18`) are usually some
  other on-board chip unrelated to your external sensor. If nothing shows
  up in `0x40`–`0x4F`, the INA226 itself still isn't on the bus — go back
  to the VCC/wiring checks above.

- **Found in `0x40`–`0x4F`** — good, the sensor is alive on the bus. Reboot
  (Debug tab → **Reboot device**) so `initINA226()` runs again and picks it
  up, and confirm you now see `[4] INA226 OK` in the log.

### 3. Wrong I2C address

The firmware probes `0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x18`
in `initINA226()`. If your board's A0/A1 straps put it outside this list,
either bridge the address pads to a probed address, or add your specific
address to the `addrs[]` array in `initINA226()`.

### 4. Sensor found, but current/power still reads 0 or negative

- **Negative current** → the external shunt's IN+/IN− are reversed. Swap
  them.
- **Zero current with real load present** → check the shunt is actually in
  series with the panel input (not just connected in parallel), and that
  IN+/IN− are soldered to the shunt terminals, not floating.
- **Wrong scale** → `setMaxCurrentShunt(20.0, 0.0015)` assumes a 1.5 mΩ
  (50A/75mV) shunt. If yours has a different rating, recalculate: shunt
  resistance (Ω) = rated mV / rated A, e.g. a 100A/75mV shunt is 0.00075 Ω.

## OTA update fails with "not enough space"

`Update.begin()` needs two app partitions to work — one to run from, one to
receive the new firmware — so it can fail over to the old one if the
upload is interrupted. This requires selecting a **partition scheme with
OTA support** in Arduino IDE before the *first* USB flash:

- Tools → **Partition Scheme** → e.g. `16M Flash (3MB APP/9.9MB FATFS)`
  (recommended for a 16MB-flash board) or `Default 4MB with spiffs (1.2MB
  APP/1.5MB SPIFFS)` for smaller boards
- Avoid anything labeled **"No OTA"** — those only have a single app slot
- Also check Tools → **Flash Size** matches your actual board (16MB boards
  should be set to `16MB (128Mb)`, not 4MB, or usable space is truncated)

This only needs to be set once, at the USB flash that introduces OTA
support. After that, `/update` works over Wi-Fi indefinitely.

## Which exported .bin file do I upload to /update?

Arduino IDE's **Sketch → Export Compiled Binary** produces several files.
For OTA (`/update`), you want only:

- **`<sketchname>.ino.bin`** — the plain application image. ✅ use this one

Not these:

| File | What it is | Use for OTA? |
|---|---|---|
| `<sketchname>.ino.bootloader.bin` | Second-stage bootloader | ❌ USB only |
| `<sketchname>.ino.partitions.bin` | Partition table | ❌ USB only |
| `<sketchname>.ino.merged.bin` | Bootloader + partitions + app combined at fixed addresses | ❌ for `esptool` full-flash, not OTA |
| `boot_app0.bin` | OTA slot-select bootloader | ❌ flashed once via USB, not touched again |
| `*_flashed.bin` | Arduino IDE's copy of what was last flashed via USB | ❌ historical record only |
| `.elf`, `.map` | Debug symbols | ❌ not flashable |

## Brownout / reboot loop when Wi-Fi starts

If the board resets right as `WiFi.softAP()` starts (visible as a garbled
boot or immediate reset with no serial output at all), this is very likely
the ESP32-S3's brownout detector tripping on the current spike from the
radio (can peak around 350mA) when powered from a weak USB source (e.g. a
laptop USB port with a long/thin cable).

- Power from a dedicated 5V/2A (or better) wall charger instead of a
  laptop's USB port.
- `WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0)` in `setup()` is *too late* to
  help — the brownout detector lives in the ROM bootloader, before any of
  your code runs.
- The Arduino IDE Tools menu for "ESP32S3 Dev Module" has no brownout
  option; disabling it permanently requires burning an eFuse via `esptool`,
  which is one-way and not recommended unless you're sure of your power
  supply otherwise.
