// LGFX_GC9A01.h
// =============
// LovyanGFX device configuration for the 1.28" 240x240 round GC9A01
// display used on the round-full-colour-TFT-display branch.
//
// Pulled out of ESPLeafSOC.ino for tidiness once the wiring/config below
// was confirmed stable on the bench - if you're still bringing up new
// hardware, it's fine to fold this back into the .ino temporarily rather
// than jumping between two files while iterating.
//
// Hardware (LilyGo T-CAN485, reusing the 12-pin IO header):
//   CLK:  GPIO33
//   MOSI: GPIO32
//   CS:   GPIO25
//   DC:   GPIO18
//   RST:  GPIO5
//   BL:   GPIO12  (PWM backlight - confirmed on current adapter PCB rev)
//
// Requires LGFX_USE_V1 to be defined and <LovyanGFX.hpp> included before
// this header - both are handled at the top of ESPLeafSOC.ino.

#pragma once

// ------------------------------------------------------------
// Display pin definitions
// ------------------------------------------------------------
#define TFT_CLK_PIN     33
#define TFT_MOSI_PIN    32
#define TFT_CS_PIN      25
#define TFT_DC_PIN      18
#define TFT_RST_PIN     5
#define TFT_BL_PIN      12    // backlight PWM

// ------------------------------------------------------------
// LovyanGFX panel/bus configuration for GC9A01, 240x240 round
// ------------------------------------------------------------
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_GC9A01 _panel;
  lgfx::Bus_SPI       _bus;
  lgfx::Light_PWM     _light;

public:
  LGFX(void) {
    {
      auto cfg = _bus.config();
      cfg.spi_host   = VSPI_HOST;
      cfg.spi_mode   = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = false;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk   = TFT_CLK_PIN;
      cfg.pin_mosi   = TFT_MOSI_PIN;
      cfg.pin_miso   = -1;
      cfg.pin_dc     = TFT_DC_PIN;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs   = TFT_CS_PIN;
      cfg.pin_rst  = TFT_RST_PIN;
      cfg.pin_busy = -1;
      cfg.panel_width  = 240;
      cfg.panel_height = 240;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.readable = false;
      cfg.invert   = true;   // GC9A01 panels are typically colour-inverted
      cfg.rgb_order = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl = TFT_BL_PIN;
      cfg.invert = false;
      cfg.freq   = 44100;
      cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};
