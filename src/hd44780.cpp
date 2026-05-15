#include "hd44780.h"

#include "pins.h"
#include "stm32g4xx_hal.h"

namespace hd44780 {

namespace {

bool g_dwtReady = false;

void enableDwt() {
  if (g_dwtReady) return;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  DWT->CYCCNT = 0;
  g_dwtReady = true;
}

void writePin(const GpioPin &pin, GPIO_PinState state) {
  HAL_GPIO_WritePin(pin.port, pin.pin, state);
}

void pulseE() {
  writePin(LCD_E_PIN, GPIO_PIN_SET);
  delayUs(1);
  writePin(LCD_E_PIN, GPIO_PIN_RESET);
  delayUs(1);
}

void writeNibble(uint8_t nibble) {
  writePin(LCD_D4_PIN, (nibble & 0x1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  writePin(LCD_D5_PIN, (nibble & 0x2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  writePin(LCD_D6_PIN, (nibble & 0x4) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  writePin(LCD_D7_PIN, (nibble & 0x8) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  pulseE();
}

void writeByte(uint8_t value, bool isData) {
  writePin(LCD_RS_PIN, isData ? GPIO_PIN_SET : GPIO_PIN_RESET);
  writeNibble((value >> 4) & 0x0F);
  writeNibble(value & 0x0F);
  delayUs(50);
}

void writeCommand(uint8_t cmd) { writeByte(cmd, false); }
void writeData(uint8_t d)      { writeByte(d, true); }

}  // namespace

void delayUs(uint32_t us) {
  enableDwt();
  const uint32_t start = DWT->CYCCNT;
  const uint32_t cycles = us * (SystemCoreClock / 1000000U);
  while ((DWT->CYCCNT - start) < cycles) { /* busy-wait */ }
}

bool init() {
  enableDwt();

  writePin(LCD_RS_PIN, GPIO_PIN_RESET);
  writePin(LCD_E_PIN, GPIO_PIN_RESET);

  HAL_Delay(50);

  writePin(LCD_RS_PIN, GPIO_PIN_RESET);
  writeNibble(0x3);
  HAL_Delay(5);

  writeNibble(0x3);
  delayUs(150);

  writeNibble(0x3);
  delayUs(150);

  writeNibble(0x2);
  delayUs(150);

  writeCommand(0x28);
  writeCommand(0x08);
  writeCommand(0x01);
  HAL_Delay(2);
  writeCommand(0x06);
  writeCommand(0x0C);

  return true;
}

void clear() {
  writeCommand(0x01);
  HAL_Delay(2);
}

void home() {
  writeCommand(0x02);
  HAL_Delay(2);
}

void setCursor(uint8_t col, uint8_t row) {
  static const uint8_t ROW_BASE[4] = {0x00, 0x40, 0x14, 0x54};
  if (row > 3) row = 3;
  if (col > 19) col = 19;
  writeCommand(0x80 | (ROW_BASE[row] + col));
}

void writeChar(char c) {
  writeData(static_cast<uint8_t>(c));
}

void writeString(const char *s) {
  if (s == nullptr) return;
  while (*s) {
    writeChar(*s++);
  }
}

void writePadded(const char *s, uint8_t width) {
  uint8_t written = 0;
  if (s != nullptr) {
    while (*s && written < width) {
      writeChar(*s++);
      ++written;
    }
  }
  while (written < width) {
    writeChar(' ');
    ++written;
  }
}

}  // namespace hd44780
