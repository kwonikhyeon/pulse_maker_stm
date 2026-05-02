#pragma once

#include <stdint.h>

constexpr float ADC_REFERENCE_VOLTAGE = 3.3f;
constexpr int ADC_RESOLUTION_BITS = 12;
constexpr int ADC_MAX_VALUE = (1 << ADC_RESOLUTION_BITS) - 1;
constexpr int ADC_AVERAGING_SAMPLES = 16;
constexpr int ADC_DUMMY_CONVERSIONS = 4;
constexpr int ADC_FILTER_SHIFT = 2;
constexpr int ADC_FILTER_DEADBAND = 4;
constexpr int ADC_MAX_SAMPLE_SPREAD = 256;
