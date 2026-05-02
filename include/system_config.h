#pragma once

#include <stdint.h>

constexpr unsigned long SERIAL_BAUD_RATE = 115200;
constexpr unsigned long READ_INTERVAL_MS = 50;

constexpr bool DASHBOARD_ENABLED = false;
constexpr bool LCD_DASHBOARD_ENABLED = false;
constexpr unsigned long LCD_DASHBOARD_INTERVAL_MS = 200;
constexpr bool STATUS_LED_ENABLED = !LCD_DASHBOARD_ENABLED;

constexpr bool ADC_DATA_LOG_ENABLED = true;
constexpr unsigned long ADC_DATA_LOG_INTERVAL_MS = 20;
