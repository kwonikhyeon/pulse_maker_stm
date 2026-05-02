#include "dashboard.h"

#include <math.h>
#include <stdio.h>

namespace {

constexpr int BOX_WIDTH = 88;
constexpr int RIGHT_COL = BOX_WIDTH;
constexpr int BAR_WIDTH = 24;
constexpr int WAVE_WIDTH = 50;

dashboard::WriteFn g_write = nullptr;
dashboard::PrintfFn g_printf = nullptr;

void out(const char *text) {
  if (g_write != nullptr) {
    g_write(text);
  }
}

void clearScreen() { out("\033[2J\033[H"); }
void rowStart() { out("|"); }

void rowEnd() {
  if (g_printf != nullptr) {
    g_printf("%*s|\r\n", 1, "");
  }
}

void boxRule(char fill) {
  out("+");
  for (int i = 0; i < BOX_WIDTH - 2; i++) {
    char s[2] = {fill, '\0'};
    out(s);
  }
  out("+");
  out("\r\n");
}

void formatUptime(char *buf, size_t bufLen, uint32_t ms) {
  uint32_t s = ms / 1000;
  uint32_t m = s / 60;
  uint32_t h = m / 60;
  m %= 60;
  s %= 60;
  snprintf(buf, bufLen, "%02lu:%02lu:%02lu",
           (unsigned long)h, (unsigned long)m, (unsigned long)s);
}

void renderFrequencyBar(float value, float minValue, float maxValue, int width) {
  const float span = maxValue - minValue;
  int filled = span > 0.0f ? (int)(((value - minValue) * width / span) + 0.5f) : 0;
  if (filled < 0) filled = 0;
  if (filled > width) filled = width;

  out("[");
  if (filled > 0) {
    for (int i = 0; i < filled; i++) out("#");
  }
  for (int i = filled; i < width; i++) out(".");
  out("]");
}

void renderEnableTag(bool enabled) {
  if (enabled) out("[ ON  ]");
  else out("[ OFF ]");
}

void renderWatchdogTag(bool tripped) {
  if (tripped) out("TRIPPED");
  else out("  ok   ");
}

void renderHeartbeatTag(bool seen, bool alive) {
  if (!seen) out("waiting");
  else if (alive) out(" alive ");
  else out("  lost ");
}

void renderFrequencyError(float commanded, float measured, bool measurementValid) {
  if (!measurementValid) {
    out("( ----- )");
    return;
  }

  const float err = measured - commanded;
  if (g_printf != nullptr) {
    g_printf("(%+6.1fHz)", err);
  }
}

void renderTitle(const DashboardState &s) {
  char uptime[16];
  formatUptime(uptime, sizeof(uptime), s.uptimeMs);
  rowStart();
  out("  NUCLEO-G474RE PULSE MAKER");
  if (g_printf != nullptr) {
    g_printf("   uptime %s", uptime);
  }
  rowEnd();
}

void renderCanHeader(const DashboardState &s) {
  rowStart();
  out("  FDCAN CONTROL");
  if (g_printf != nullptr) {
    g_printf("   ID 0x%03lX | %lu bps",
             (unsigned long)s.canControlId,
             (unsigned long)s.canBaudRate);
  }
  rowEnd();
}

void renderCanStatusRow(const DashboardState &s) {
  rowStart();
  out("   PWM ");
  renderEnableTag(s.pwmEnabled);
  out("   watchdog ");
  renderWatchdogTag(s.canWatchdogTriggered);
  out("   pc heartbeat ");
  renderHeartbeatTag(s.pcHeartbeatSeen, s.pcHeartbeatAlive);
  rowEnd();
}

void renderCommandRow(const DashboardState &s) {
  rowStart();
  if (g_printf != nullptr) {
    if (s.hasReceivedCommand) {
      g_printf("   last cmd %-7s   valid %lu   invalid %lu   age %lu ms",
               s.lastCanCommandName,
               (unsigned long)s.canCommandCount,
               (unsigned long)s.canInvalidCommandCount,
               (unsigned long)s.lastCanCommandAgeMs);
    } else {
      g_printf("   last cmd -         valid 0       invalid %lu       age -",
               (unsigned long)s.canInvalidCommandCount);
    }
  }
  rowEnd();
}

void renderHeartbeatRow(const DashboardState &s) {
  rowStart();
  if (g_printf != nullptr) {
    g_printf("   PC 0x%03lX rx %lu",
             (unsigned long)s.pcHeartbeatId,
             (unsigned long)s.pcHeartbeatCount);
    if (s.pcHeartbeatSeen) {
      g_printf(" (%lums ago)", (unsigned long)s.lastPcHeartbeatAgeMs);
    } else {
      out(" (no rx yet)");
    }
    g_printf("   MCU 0x%03lX tx %lu @ %lums   wd %lums",
             (unsigned long)s.teensyHeartbeatId,
             (unsigned long)s.teensyHeartbeatCount,
             (unsigned long)s.heartbeatTxIntervalMs,
             (unsigned long)s.canWatchdogTimeoutMs);
  }
  rowEnd();
}

void renderCommandedHeader() {
  rowStart();
  out("  PWM OUTPUT  (ADC frequency, CAN duty command)");
  rowEnd();
}

void renderCommandedRow(const DashboardChannel &ch) {
  rowStart();
  if (g_printf != nullptr) {
    g_printf("   %-2s %-16s ADC %4d %4.2fV %4.0fHz duty %5.1f%%  ",
             ch.label,
             ch.pwmPin,
             ch.adcRaw,
             ch.voltage,
             ch.commandedFrequencyHz,
             ch.commandedDutyPercent);
  }
  renderFrequencyBar(ch.commandedFrequencyHz, ch.minFrequencyHz, ch.maxFrequencyHz, BAR_WIDTH);
  rowEnd();
}

void renderMeasuredHeader() {
  rowStart();
  out("  PWM MEASURED  (jumper feedback, frequency delta)");
  rowEnd();
}

void renderMeasuredRow(const DashboardChannel &ch) {
  rowStart();
  if (g_printf == nullptr) {
    rowEnd();
    return;
  }

  if (!ch.measurement.valid) {
    g_printf("   %-10s no valid pulses  (%s)",
             ch.measurePin,
             ch.inputHigh ? "steady HIGH" : "steady LOW ");
    rowEnd();
    return;
  }

  const float frequencyHz = 1000000.0f / (float)ch.measurement.periodUs;
  const float measuredDuty = (float)ch.measurement.highUs * 100.0f /
                             (float)ch.measurement.periodUs;
  g_printf("   %-10s %7.2f Hz  period %4lu us  duty %5.2f%%  ",
           ch.measurePin,
           frequencyHz,
           (unsigned long)ch.measurement.periodUs,
           measuredDuty);
  renderFrequencyError(ch.commandedFrequencyHz, frequencyHz, true);
  rowEnd();
}

void renderWaveformHeader() {
  rowStart();
  out("  WAVEFORM");
  rowEnd();
}

void renderWaveformRow(const DashboardChannel &ch) {
  rowStart();
  if (g_printf != nullptr) {
    g_printf("   %-10s ", ch.measurePin);
  }

  if (!ch.measurement.valid) {
    for (int i = 0; i < WAVE_WIDTH + 3; i++) {
      out(ch.inputHigh ? "-" : "_");
    }
    rowEnd();
    return;
  }

  int high = (int)((float)ch.measurement.highUs * WAVE_WIDTH /
                   (float)ch.measurement.periodUs + 0.5f);
  if (high < 0) high = 0;
  if (high > WAVE_WIDTH) high = WAVE_WIDTH;

  out("|");
  for (int i = 0; i < high; i++) out("-");
  out("|");
  for (int i = high; i < WAVE_WIDTH; i++) out("_");
  out("|");
  rowEnd();
}

}  // namespace

namespace dashboard {

void setOutput(WriteFn writeFn, PrintfFn printfFn) {
  g_write = writeFn;
  g_printf = printfFn;
}

void render(const DashboardState &state) {
  if (g_write == nullptr || g_printf == nullptr) {
    return;
  }

  clearScreen();

  boxRule('=');
  renderTitle(state);
  boxRule('-');

  renderCanHeader(state);
  renderCanStatusRow(state);
  renderCommandRow(state);
  renderHeartbeatRow(state);
  boxRule('-');

  renderCommandedHeader();
  renderCommandedRow(state.ch1);
  renderCommandedRow(state.ch2);
  boxRule('-');

  renderMeasuredHeader();
  renderMeasuredRow(state.ch1);
  renderMeasuredRow(state.ch2);
  boxRule('-');

  renderWaveformHeader();
  renderWaveformRow(state.ch1);
  renderWaveformRow(state.ch2);
  boxRule('=');
}

}  // namespace dashboard
