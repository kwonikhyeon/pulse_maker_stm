#pragma once

#include <stdint.h>

namespace hd44780 {

bool init();
void clear();
void home();
void setCursor(uint8_t col, uint8_t row);
void writeChar(char c);
void writeString(const char *s);
void writePadded(const char *s, uint8_t width);
void delayUs(uint32_t us);

}  // namespace hd44780
