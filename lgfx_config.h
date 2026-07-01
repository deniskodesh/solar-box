/*******************************************************************************
 *  Solar Monitor — lgfx_config.h
 *  LovyanGFX config for the ESP32-S3 2.8" ES3C28P board (lcdwiki),
 *  ILI9341 panel + FT6336 touch.
 *
 *  Pins taken from lcdwiki's official pinout table for this board. If
 *  something doesn't match your board, this is the first place to check.
 *******************************************************************************/

#pragma once
#include <LovyanGFX.hpp>

// ───────────────────────── DISPLAY PINS (SPI) ─────────────────────────
static constexpr int PIN_MISO   = 13;
static constexpr int PIN_MOSI   = 11;
static constexpr int PIN_SCLK   = 12;
static constexpr int PIN_LCD_CS = 10;
static constexpr int PIN_DC     = 46;
static constexpr int PIN_RST    = -1;  // shares reset with the ESP32, no dedicated pin
static constexpr int PIN_BL     = 45;

// ───────────────────────── TOUCH PINS (I2C) ─────────────────────────
static constexpr int I2C_SDA    = 16;
static constexpr int I2C_SCL    = 15;
static constexpr int TOUCH_RST  = 18;
static constexpr int TOUCH_INT  = 17;
static constexpr int TOUCH_I2C_ADDRESS = 0x38; // FT6336

// ───────────────────────── SCREEN SIZE ─────────────────────────
static constexpr uint16_t SCREEN_WIDTH  = 240;
static constexpr uint16_t SCREEN_HEIGHT = 320;

struct LGFX : public lgfx::LGFX_Device {

  lgfx::Panel_ILI9341 _panel_instance;
  lgfx::Touch_FT5x06  _touch_instance;   // compatible with FT6336
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Light_PWM     _light_instance;

  LGFX(void) {
    // Panel
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = PIN_LCD_CS;
      cfg.pin_rst          = PIN_RST;
      cfg.pin_busy         = -1;
      cfg.memory_width     = SCREEN_WIDTH;
      cfg.memory_height    = SCREEN_HEIGHT;
      cfg.panel_width      = SCREEN_WIDTH;
      cfg.panel_height     = SCREEN_HEIGHT;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 3;     // board orientation — tune on first test
      cfg.invert           = true;  // if colors look inverted (negative), try false
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = true;
      cfg.rgb_order        = false;
      cfg.bus_shared       = true;
      cfg.dlen_16bit       = false;
      _panel_instance.config(cfg);
    }

    // SPI bus
    {
      auto cfg = _bus_instance.config();
      cfg.pin_sclk    = PIN_SCLK;
      cfg.pin_mosi    = PIN_MOSI;
      cfg.pin_miso    = PIN_MISO;
      cfg.pin_dc      = PIN_DC;
      cfg.spi_host    = SPI3_HOST;  // ESP32-S3 has no VSPI_HOST/HSPI_HOST, use SPI3_HOST
      cfg.freq_write  = 40000000;
      cfg.freq_read   = 10000000;
      cfg.dma_channel = 1;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    // Backlight
    {
      auto cfg = _light_instance.config();
      cfg.pin_bl      = PIN_BL;
      cfg.invert      = false;
      cfg.freq        = 1000;
      cfg.pwm_channel = 0;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    // Touch
    {
      auto cfg = _touch_instance.config();
      cfg.x_min           = 0;
      cfg.x_max           = SCREEN_WIDTH - 1;
      cfg.y_min           = 0;
      cfg.y_max           = SCREEN_HEIGHT - 1;
      cfg.offset_rotation = 2;     // tune together with the panel's offset_rotation
      cfg.pin_int         = TOUCH_INT;
      cfg.pin_rst          = TOUCH_RST;
      cfg.pin_sda          = I2C_SDA;
      cfg.pin_scl          = I2C_SCL;
      cfg.i2c_port         = 0;
      cfg.i2c_addr         = TOUCH_I2C_ADDRESS;
      cfg.freq             = 400000;
      _touch_instance.config(cfg);
      _panel_instance.setTouch(&_touch_instance);
    }

    setPanel(&_panel_instance);
  }
};
