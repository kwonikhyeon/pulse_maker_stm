#include "lcd_dashboard.h"

#include "hd44780.h"
#include "system_config.h"
#include "stm32g4xx_hal.h"

#include <stdio.h>
#include <string.h>

namespace lcd_dashboard {

namespace {

bool g_ready = false;
char g_prevRow[4][21] = {{0}};
uint32_t g_lastRenderMs = 0;
uint8_t g_heartbeatIdx = 0;
constexpr char HEARTBEAT[] = "|/-\\";

void formatMeasField(char *out, const PulseMeasurement &m) {
  if (!m.valid || m.periodUs == 0) {
    memcpy(out, "   --", 6);
    return;
  }
  uint32_t hz = 1000000UL / m.periodUs;
  if (hz > 99999U) hz = 99999U;
  snprintf(out, 6, "%5lu", static_cast<unsigned long>(hz));
}

void formatStatusRow(char *out, const DashboardState &s, char heartbeat) {
  const char *pwm = s.pwmEnabled ? "ON " : "OFF";
  const char *can;
  if (!s.hasReceivedCommand) {
    can = "--";
  } else if (s.canWatchdogTriggered) {
    can = "WD";
  } else {
    can = "OK";
  }
  snprintf(out, 21, "PWM:%s CAN:%s     %c", pwm, can, heartbeat);
}

void formatChannelRow(char *out, int idx, const DashboardChannel &ch) {
  int freq = static_cast<int>(ch.commandedFrequencyHz + 0.5f);
  if (freq < 0)     freq = 0;
  if (freq > 99999) freq = 99999;
  float duty = ch.commandedDutyPercent;
  if (duty < 0.0f)   duty = 0.0f;
  if (duty > 100.0f) duty = 100.0f;
  snprintf(out, 21, "CH%d:%5dHz %5.1f%%  ", idx, freq, duty);
}

void formatMeasureRow(char *out, const DashboardState &s) {
  char m1[6];
  char m2[6];
  formatMeasField(m1, s.ch1.measurement);
  formatMeasField(m2, s.ch2.measurement);
  snprintf(out, 21, "M1:%s M2:%s   ", m1, m2);
}

void renderStaticLabels() {
  hd44780::clear();
  memset(g_prevRow, 0, sizeof(g_prevRow));
}

}  // namespace

bool init() {
  if (!hd44780::init()) {
    g_ready = false;
    return false;
  }
  renderStaticLabels();
  g_ready = true;
  g_lastRenderMs = 0;
  g_heartbeatIdx = 0;
  return true;
}

// Temporary SPI-compatible shim; removed in Task 11.
bool init(SPI_HandleTypeDef &) {
  return init();
}

bool isReady() {
  return g_ready;
}

void render(const DashboardState &state) {
  if (!g_ready) return;

  const uint32_t now = HAL_GetTick();
  if (now - g_lastRenderMs < LCD_DASHBOARD_INTERVAL_MS) return;
  g_lastRenderMs = now;

  char row[4][21];
  formatStatusRow(row[0], state, HEARTBEAT[g_heartbeatIdx]);
  formatChannelRow(row[1], 1, state.ch1);
  formatChannelRow(row[2], 2, state.ch2);
  formatMeasureRow(row[3], state);
  g_heartbeatIdx = (g_heartbeatIdx + 1) & 0x03;

  for (int r = 0; r < 4; ++r) {
    if (memcmp(row[r], g_prevRow[r], 20) != 0) {
      hd44780::setCursor(0, static_cast<uint8_t>(r));
      for (int c = 0; c < 20; ++c) {
        hd44780::writeChar(row[r][c]);
      }
      memcpy(g_prevRow[r], row[r], 21);
    }
  }
}

}  // namespace lcd_dashboard
