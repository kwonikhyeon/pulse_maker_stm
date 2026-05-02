#include "lcd_dashboard.h"

#include "pins.h"

#include <stddef.h>
#include <stdint.h>

namespace {

constexpr uint16_t LCD_WIDTH = 480;
constexpr uint16_t LCD_HEIGHT = 320;

constexpr uint16_t COLOR_BACKGROUND = 0x0841;
constexpr uint16_t COLOR_PANEL = 0x18E3;
constexpr uint16_t COLOR_ACCENT = 0x07E0;
constexpr uint16_t COLOR_WARNING = 0xF800;
constexpr uint16_t COLOR_MUTED = 0x6B4D;

SPI_HandleTypeDef *g_spi = nullptr;
bool g_ready = false;

void delayMs(uint32_t ms) {
  HAL_Delay(ms);
}

void writePin(const GpioPin &pin, GPIO_PinState state) {
  HAL_GPIO_WritePin(pin.port, pin.pin, state);
}

void select() {
  writePin(LCD_CS_PIN, GPIO_PIN_RESET);
}

void deselect() {
  writePin(LCD_CS_PIN, GPIO_PIN_SET);
}

bool transmit(const uint8_t *data, uint16_t len) {
  if (g_spi == nullptr || data == nullptr || len == 0) {
    return false;
  }
  return HAL_SPI_Transmit(g_spi, const_cast<uint8_t *>(data), len, 100) == HAL_OK;
}

bool writeCommand(uint8_t command) {
  writePin(LCD_DC_PIN, GPIO_PIN_RESET);
  select();
  const bool ok = transmit(&command, 1);
  deselect();
  return ok;
}

bool writeData(const uint8_t *data, uint16_t len) {
  writePin(LCD_DC_PIN, GPIO_PIN_SET);
  select();
  const bool ok = transmit(data, len);
  deselect();
  return ok;
}

bool writeData8(uint8_t value) {
  return writeData(&value, 1);
}

void resetPanel() {
  writePin(LCD_RST_PIN, GPIO_PIN_SET);
  delayMs(5);
  writePin(LCD_RST_PIN, GPIO_PIN_RESET);
  delayMs(20);
  writePin(LCD_RST_PIN, GPIO_PIN_SET);
  delayMs(120);
}

void setAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  uint8_t data[4];

  writeCommand(0x2A);
  data[0] = static_cast<uint8_t>(x0 >> 8);
  data[1] = static_cast<uint8_t>(x0 & 0xFF);
  data[2] = static_cast<uint8_t>(x1 >> 8);
  data[3] = static_cast<uint8_t>(x1 & 0xFF);
  writeData(data, sizeof(data));

  writeCommand(0x2B);
  data[0] = static_cast<uint8_t>(y0 >> 8);
  data[1] = static_cast<uint8_t>(y0 & 0xFF);
  data[2] = static_cast<uint8_t>(y1 >> 8);
  data[3] = static_cast<uint8_t>(y1 & 0xFF);
  writeData(data, sizeof(data));

  writeCommand(0x2C);
}

void rgb565ToRgb666(uint16_t color, uint8_t &r, uint8_t &g, uint8_t &b) {
  r = static_cast<uint8_t>((color >> 8) & 0xF8);
  g = static_cast<uint8_t>((color >> 3) & 0xFC);
  b = static_cast<uint8_t>((color << 3) & 0xF8);
}

void fillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
  if (!g_ready || x >= LCD_WIDTH || y >= LCD_HEIGHT || w == 0 || h == 0) {
    return;
  }
  if ((x + w) > LCD_WIDTH) {
    w = LCD_WIDTH - x;
  }
  if ((y + h) > LCD_HEIGHT) {
    h = LCD_HEIGHT - y;
  }

  uint8_t r;
  uint8_t g;
  uint8_t b;
  rgb565ToRgb666(color, r, g, b);

  uint8_t chunk[96];
  for (size_t i = 0; i < sizeof(chunk); i += 3) {
    chunk[i] = r;
    chunk[i + 1] = g;
    chunk[i + 2] = b;
  }

  setAddressWindow(x, y, static_cast<uint16_t>(x + w - 1), static_cast<uint16_t>(y + h - 1));
  writePin(LCD_DC_PIN, GPIO_PIN_SET);
  select();
  uint32_t remainingBytes = static_cast<uint32_t>(w) * static_cast<uint32_t>(h) * 3U;
  while (remainingBytes > 0) {
    const uint16_t n = remainingBytes > sizeof(chunk)
                           ? static_cast<uint16_t>(sizeof(chunk))
                           : static_cast<uint16_t>(remainingBytes);
    if (!transmit(chunk, n)) {
      break;
    }
    remainingBytes -= n;
  }
  deselect();
}

uint16_t barWidthFromAdc(const DashboardChannel &ch) {
  if (ch.adcMax <= 0 || ch.adcRaw <= 0) {
    return 0;
  }
  const int raw = ch.adcRaw > ch.adcMax ? ch.adcMax : ch.adcRaw;
  return static_cast<uint16_t>((static_cast<uint32_t>(raw) * 180U) /
                               static_cast<uint32_t>(ch.adcMax));
}

void renderStaticLayout() {
  fillRect(0, 0, LCD_WIDTH, LCD_HEIGHT, COLOR_BACKGROUND);
  fillRect(0, 0, LCD_WIDTH, 36, COLOR_PANEL);
  fillRect(16, 56, 448, 84, COLOR_PANEL);
  fillRect(16, 156, 448, 84, COLOR_PANEL);
  fillRect(16, 256, 448, 42, COLOR_PANEL);
}

void renderChannelBars(const DashboardState &state) {
  fillRect(40, 86, 180, 16, COLOR_MUTED);
  fillRect(40, 86, barWidthFromAdc(state.ch1), 16, COLOR_ACCENT);

  fillRect(40, 186, 180, 16, COLOR_MUTED);
  fillRect(40, 186, barWidthFromAdc(state.ch2), 16, COLOR_ACCENT);
}

void renderStatusBand(const DashboardState &state) {
  const uint16_t color = state.pwmEnabled && !state.canWatchdogTriggered
                             ? COLOR_ACCENT
                             : COLOR_WARNING;
  fillRect(440, 8, 24, 20, color);
}

bool initIli9488() {
  resetPanel();

  writeCommand(0x01);
  delayMs(120);

  writeCommand(0x11);
  delayMs(120);

  writeCommand(0x3A);
  writeData8(0x66);

  writeCommand(0x36);
  writeData8(0x28);

  writeCommand(0x29);
  delayMs(20);

  g_ready = true;
  renderStaticLayout();
  return true;
}

}  // namespace

namespace lcd_dashboard {

bool init(SPI_HandleTypeDef &spi) {
  g_spi = &spi;
  g_ready = false;
  return initIli9488();
}

bool isReady() {
  return g_ready;
}

void render(const DashboardState &state) {
  if (!g_ready) {
    return;
  }

  renderStatusBand(state);
  renderChannelBars(state);
}

}  // namespace lcd_dashboard
