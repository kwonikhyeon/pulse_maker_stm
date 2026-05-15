#include "adc_config.h"
#include "can_config.h"
#include "dashboard.h"
#include "lcd_dashboard.h"
#include "pins.h"
#include "pwm_config.h"
#include "system_config.h"

#include "stm32g4xx_hal.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr bool ENABLE_ADC_INPUTS = true;
constexpr bool ENABLE_PWM_OUTPUTS = true;
constexpr bool ENABLE_FDCAN = true;

ADC_HandleTypeDef hadc1;
FDCAN_HandleTypeDef hfdcan1;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef hlpuart1;

bool serialReady = false;
volatile bool pwmEnabled = false;
uint32_t lastCanCommandUs = 0;
uint32_t canCommandCount = 0;
uint32_t canInvalidCommandCount = 0;
uint8_t lastCanCommand = CAN_CMD_OFF;
bool canWatchdogTriggered = false;
uint32_t lastPcHeartbeatUs = 0;
uint32_t lastMcuHeartbeatTxUs = 0;
uint32_t lastPulseTelemetryTxUs = 0;
uint32_t lastDashboardRenderMs = 0;
uint32_t lastLcdDashboardRenderMs = 0;
uint32_t lastAdcLogMs = 0;
uint32_t pcHeartbeatCount = 0;
uint32_t mcuHeartbeatCount = 0;
uint8_t pulseTelemetrySequence = 0;
float lastPwm1FrequencyHz = 0.0f;
float lastPwm2FrequencyHz = 0.0f;
uint16_t pwm1DutyValue = PWM_DEFAULT_DUTY_VALUE;
uint16_t pwm2DutyValue = PWM_DEFAULT_DUTY_VALUE;
bool hasRenderedDashboard = false;
DashboardState lastRenderedDashboard{};
bool hasRenderedLcdDashboard = false;
DashboardState lastRenderedLcdDashboard{};

struct PulseCapture {
  volatile uint32_t lastRiseUs = 0;
  volatile uint32_t lastEdgeUs = 0;
  volatile uint32_t highUs = 0;
  volatile uint32_t periodUs = 0;
  volatile bool hasMeasurement = false;
  volatile bool seenRise = false;
};

struct CanFrame {
  uint32_t id = 0;
  uint8_t len = 0;
  bool extended = false;
  bool remote = false;
  uint8_t data[8] = {};
};

struct AdcFilter {
  bool initialized = false;
  int value = ADC_MAX_VALUE / 2;
  int firstSample = 0;
  int minSample = 0;
  int maxSample = 0;
  int trimmedMean = ADC_MAX_VALUE / 2;
  int filtered = ADC_MAX_VALUE / 2;
  int validSamples = 0;
  uint32_t rejectedBatches = 0;
};

PulseCapture pwm1Capture;
PulseCapture pwm2Capture;
AdcFilter pot1Filter;
AdcFilter pot2Filter;

uint32_t micros32() {
  const uint32_t reload = SysTick->LOAD + 1U;
  uint32_t tick1;
  uint32_t tick2;
  uint32_t current;

  do {
    tick1 = HAL_GetTick();
    current = SysTick->VAL;
    tick2 = HAL_GetTick();
  } while (tick1 != tick2);

  const uint32_t elapsed = ((reload - current) * 1000U) / reload;
  return (tick1 * 1000U) + elapsed;
}

void serialWrite(const char *text) {
  if (text == nullptr) {
    return;
  }

  (void)HAL_UART_Transmit(&hlpuart1,
                          reinterpret_cast<uint8_t *>(const_cast<char *>(text)),
                          static_cast<uint16_t>(strlen(text)),
                          1000);
}

void serialPrintf(const char *format, ...) {
  char buffer[192];
  va_list args;
  va_start(args, format);
  const int written = vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);

  if (written <= 0) {
    return;
  }

  const size_t len = written < static_cast<int>(sizeof(buffer))
                         ? static_cast<size_t>(written)
                         : sizeof(buffer) - 1U;
  (void)HAL_UART_Transmit(&hlpuart1,
                          reinterpret_cast<uint8_t *>(buffer),
                          static_cast<uint16_t>(len),
                          1000);
}

[[noreturn]] void errorHandler() {
  while (true) {
    if (STATUS_LED_ENABLED) {
      HAL_GPIO_TogglePin(STATUS_LED_PIN.port, STATUS_LED_PIN.pin);
    }
    for (volatile uint32_t i = 0; i < 800000U; i++) {
    }
  }
}

[[noreturn]] void fatal(const char *message) {
  if (serialReady) {
    serialWrite("\r\nFATAL: ");
    serialWrite(message);
    serialWrite("\r\n");
  }
  errorHandler();
}

void setPin(const GpioPin &pin, GPIO_PinState state) {
  HAL_GPIO_WritePin(pin.port, pin.pin, state);
}

bool readPin(const GpioPin &pin) {
  return HAL_GPIO_ReadPin(pin.port, pin.pin) == GPIO_PIN_SET;
}

const char *canCommandName(uint8_t command) {
  switch (command) {
    case CAN_CMD_OFF:
      return "OFF";
    case CAN_CMD_ON:
      return "ON";
    case CAN_CMD_TOGGLE:
      return "TOGGLE";
    case CAN_CMD_SET_DUTY:
      return "SET_DUTY";
    default:
      return "UNKNOWN";
  }
}

uint16_t getU16Le(const uint8_t *buffer, uint8_t offset) {
  return static_cast<uint16_t>(buffer[offset]) |
         (static_cast<uint16_t>(buffer[offset + 1]) << 8);
}

void putU16Le(uint8_t *buffer, uint8_t offset, uint16_t value) {
  buffer[offset] = static_cast<uint8_t>(value & 0xFFu);
  buffer[offset + 1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
}

uint16_t clampU16(uint32_t value) {
  return value > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(value);
}

bool applyCanDutyCommand(const CanFrame &frame) {
  if (frame.len < 4) {
    return false;
  }

  const uint8_t channelMask = frame.data[1];
  if ((channelMask & CAN_DUTY_CHANNEL_ALL) == 0 ||
      (channelMask & ~CAN_DUTY_CHANNEL_ALL) != 0) {
    return false;
  }

  uint16_t dutyValue = getU16Le(frame.data, 2);
  if (dutyValue > PWM_MAX_VALUE) {
    dutyValue = PWM_MAX_VALUE;
  }

  if ((channelMask & CAN_DUTY_CHANNEL_1) != 0) {
    pwm1DutyValue = dutyValue;
  }
  if ((channelMask & CAN_DUTY_CHANNEL_2) != 0) {
    pwm2DutyValue = dutyValue;
  }

  return true;
}

void handleCanCommand(const CanFrame &frame) {
  if (frame.extended || frame.remote || frame.len < 1) {
    return;
  }

  if (frame.id == PC_HEARTBEAT_ID) {
    if (frame.data[0] == HEARTBEAT_MAGIC) {
      lastPcHeartbeatUs = micros32();
      pcHeartbeatCount++;
    }
    return;
  }

  if (frame.id != CAN_CONTROL_ID) {
    return;
  }

  const uint8_t command = frame.data[0];

  switch (command) {
    case CAN_CMD_OFF:
      pwmEnabled = false;
      break;
    case CAN_CMD_ON:
      pwmEnabled = true;
      break;
    case CAN_CMD_TOGGLE:
      pwmEnabled = !pwmEnabled;
      break;
    case CAN_CMD_SET_DUTY:
      if (!applyCanDutyCommand(frame)) {
        canInvalidCommandCount++;
        return;
      }
      break;
    default:
      canInvalidCommandCount++;
      return;
  }

  lastCanCommand = command;
  lastCanCommandUs = micros32();
  lastPcHeartbeatUs = lastCanCommandUs;
  canCommandCount++;
  canWatchdogTriggered = false;
}

uint8_t fdcanDlcToBytes(uint32_t dlc) {
  switch (dlc) {
    case FDCAN_DLC_BYTES_0: return 0;
    case FDCAN_DLC_BYTES_1: return 1;
    case FDCAN_DLC_BYTES_2: return 2;
    case FDCAN_DLC_BYTES_3: return 3;
    case FDCAN_DLC_BYTES_4: return 4;
    case FDCAN_DLC_BYTES_5: return 5;
    case FDCAN_DLC_BYTES_6: return 6;
    case FDCAN_DLC_BYTES_7: return 7;
    case FDCAN_DLC_BYTES_8: return 8;
    default: return 8;
  }
}

uint32_t bytesToFdcanDlc(uint8_t len) {
  switch (len) {
    case 0: return FDCAN_DLC_BYTES_0;
    case 1: return FDCAN_DLC_BYTES_1;
    case 2: return FDCAN_DLC_BYTES_2;
    case 3: return FDCAN_DLC_BYTES_3;
    case 4: return FDCAN_DLC_BYTES_4;
    case 5: return FDCAN_DLC_BYTES_5;
    case 6: return FDCAN_DLC_BYTES_6;
    case 7: return FDCAN_DLC_BYTES_7;
    default: return FDCAN_DLC_BYTES_8;
  }
}

void readCanCommands() {
  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U) {
    FDCAN_RxHeaderTypeDef header{};
    uint8_t data[8] = {};

    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
      return;
    }

    CanFrame frame{};
    frame.id = header.Identifier;
    frame.len = fdcanDlcToBytes(header.DataLength);
    frame.extended = header.IdType != FDCAN_STANDARD_ID;
    frame.remote = header.RxFrameType != FDCAN_DATA_FRAME;
    memcpy(frame.data, data, sizeof(frame.data));
    handleCanCommand(frame);
  }
}

bool sendCanFrame(uint32_t id, const uint8_t *data, uint8_t len) {
  if (len > 8U || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
    return false;
  }

  FDCAN_TxHeaderTypeDef header{};
  header.Identifier = id;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = bytesToFdcanDlc(len);
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  header.MessageMarker = 0;

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,
                                       &header,
                                       const_cast<uint8_t *>(data)) == HAL_OK;
}

float mapAdcToFrequencyHz(int adcRaw) {
  if (adcRaw < 0) {
    adcRaw = 0;
  } else if (adcRaw > ADC_MAX_VALUE) {
    adcRaw = ADC_MAX_VALUE;
  }

  return PWM_MIN_FREQUENCY_HZ +
         static_cast<float>(adcRaw) * (PWM_MAX_FREQUENCY_HZ - PWM_MIN_FREQUENCY_HZ) /
             static_cast<float>(ADC_MAX_VALUE);
}

uint32_t timerPeriodFromFrequency(float frequencyHz) {
  if (frequencyHz < PWM_MIN_FREQUENCY_HZ) {
    frequencyHz = PWM_MIN_FREQUENCY_HZ;
  } else if (frequencyHz > PWM_MAX_FREQUENCY_HZ) {
    frequencyHz = PWM_MAX_FREQUENCY_HZ;
  }

  const uint32_t timerHz = 1000000U;
  uint32_t period = static_cast<uint32_t>((static_cast<float>(timerHz) / frequencyHz) + 0.5f);
  if (period < 2U) {
    period = 2U;
  }
  return period - 1U;
}

void setPwmDuty(TIM_HandleTypeDef &timer, uint32_t channel, uint16_t dutyValue) {
  const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&timer);
  const uint32_t pulse = ((arr + 1U) * dutyValue) / PWM_MAX_VALUE;
  __HAL_TIM_SET_COMPARE(&timer, channel, pulse);
}

void updatePwm(TIM_HandleTypeDef &timer,
               uint32_t channel,
               float frequencyHz,
               float &lastFrequencyHz,
               uint16_t dutyValue) {
  if (!ENABLE_PWM_OUTPUTS) {
    (void)timer;
    (void)channel;
    (void)dutyValue;
    lastFrequencyHz = frequencyHz;
    return;
  }

  const float delta = frequencyHz > lastFrequencyHz
                          ? frequencyHz - lastFrequencyHz
                          : lastFrequencyHz - frequencyHz;
  if (lastFrequencyHz == 0.0f || delta >= 1.0f) {
    __HAL_TIM_DISABLE(&timer);
    __HAL_TIM_SET_AUTORELOAD(&timer, timerPeriodFromFrequency(frequencyHz));
    __HAL_TIM_SET_COUNTER(&timer, 0);
    __HAL_TIM_ENABLE(&timer);
    lastFrequencyHz = frequencyHz;
  }
  setPwmDuty(timer, channel, dutyValue);
}

void sendMcuHeartbeat() {
  const uint32_t nowUs = micros32();
  if ((nowUs - lastMcuHeartbeatTxUs) < HEARTBEAT_TX_INTERVAL_US) {
    return;
  }

  const uint8_t data[1] = {HEARTBEAT_MAGIC};
  if (sendCanFrame(TEENSY_HEARTBEAT_ID, data, sizeof(data))) {
    lastMcuHeartbeatTxUs = nowUs;
    mcuHeartbeatCount++;
  }
}

void sendPulseTelemetryFrame(uint32_t frameId,
                             uint8_t sequence,
                             float commandedFrequencyHz,
                             const PulseMeasurement &measurement,
                             bool inputHigh) {
  uint8_t flags = 0;
  if (measurement.valid) flags |= 0x01;
  if (inputHigh) flags |= 0x02;
  if (pwmEnabled) flags |= 0x04;
  if (canWatchdogTriggered) flags |= 0x08;

  uint8_t data[8] = {};
  data[0] = sequence;
  data[1] = flags;
  putU16Le(data, 2, clampU16(static_cast<uint32_t>(commandedFrequencyHz + 0.5f)));
  putU16Le(data, 4, clampU16(measurement.highUs));
  putU16Le(data, 6, clampU16(measurement.periodUs));

  sendCanFrame(frameId, data, sizeof(data));
}

void sendPulseTelemetry(float pwm1FrequencyHz, float pwm2FrequencyHz,
                        const PulseMeasurement &m1,
                        const PulseMeasurement &m2) {
  const uint32_t nowUs = micros32();
  if ((nowUs - lastPulseTelemetryTxUs) < PULSE_TELEMETRY_TX_INTERVAL_US) {
    return;
  }

  const uint8_t sequence = pulseTelemetrySequence++;
  sendPulseTelemetryFrame(PWM_1_TELEMETRY_ID, sequence, pwm1FrequencyHz, m1,
                          readPin(PWM_1_MEASURE_PIN));
  sendPulseTelemetryFrame(PWM_2_TELEMETRY_ID, sequence, pwm2FrequencyHz, m2,
                          readPin(PWM_2_MEASURE_PIN));
  lastPulseTelemetryTxUs = nowUs;
}

void updatePulseCapture(PulseCapture &capture, const GpioPin &pin) {
  const uint32_t nowUs = micros32();
  capture.lastEdgeUs = nowUs;

  if (readPin(pin)) {
    if (capture.seenRise) {
      capture.periodUs = nowUs - capture.lastRiseUs;
      capture.hasMeasurement = true;
    }
    capture.lastRiseUs = nowUs;
    capture.seenRise = true;
  } else if (capture.seenRise) {
    capture.highUs = nowUs - capture.lastRiseUs;
  }
}

PulseMeasurement readPulseMeasurement(PulseCapture &capture) {
  PulseMeasurement measurement;
  const uint32_t nowUs = micros32();
  uint32_t lastEdgeUs = 0;

  __disable_irq();
  measurement.highUs = capture.highUs;
  measurement.periodUs = capture.periodUs;
  lastEdgeUs = capture.lastEdgeUs;
  measurement.valid = capture.hasMeasurement &&
                      capture.periodUs > 0 &&
                      capture.highUs <= capture.periodUs &&
                      (nowUs - lastEdgeUs) <= PULSE_TIMEOUT_US;
  __enable_irq();

  return measurement;
}

bool readAdcOnce(uint32_t &value) {
  if (HAL_ADC_Start(&hadc1) != HAL_OK) {
    return false;
  }
  if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
    HAL_ADC_Stop(&hadc1);
    return false;
  }
  value = HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);
  return true;
}

int applyAdcFilter(AdcFilter &filter, int raw) {
  if (!filter.initialized) {
    filter.value = raw;
    filter.filtered = raw;
    filter.initialized = true;
    return filter.value;
  }

  const int delta = raw - filter.value;
  if (delta > -ADC_FILTER_DEADBAND && delta < ADC_FILTER_DEADBAND) {
    return filter.value;
  }

  if (delta > 0) {
    filter.value += (delta + ((1 << ADC_FILTER_SHIFT) - 1)) >> ADC_FILTER_SHIFT;
  } else {
    filter.value -= ((-delta) + ((1 << ADC_FILTER_SHIFT) - 1)) >> ADC_FILTER_SHIFT;
  }

  if (filter.value < 0) {
    filter.value = 0;
  } else if (filter.value > ADC_MAX_VALUE) {
    filter.value = ADC_MAX_VALUE;
  }

  return filter.value;
}

int readAdcChannel(uint32_t channel, AdcFilter &filter) {
  if (!ENABLE_ADC_INPUTS) {
    (void)channel;
    (void)filter;
    return ADC_MAX_VALUE / 2;
  }

  ADC_ChannelConfTypeDef config{};
  config.Channel = channel;
  config.Rank = ADC_REGULAR_RANK_1;
  config.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  config.SingleDiff = ADC_SINGLE_ENDED;
  config.OffsetNumber = ADC_OFFSET_NONE;
  config.Offset = 0;

  if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK) {
    return filter.value;
  }

  uint32_t discard = 0;
  for (int i = 0; i < ADC_DUMMY_CONVERSIONS; i++) {
    (void)readAdcOnce(discard);
  }

  uint32_t sum = 0;
  uint32_t minValue = ADC_MAX_VALUE;
  uint32_t maxValue = 0;
  uint32_t firstSample = 0;
  int validSamples = 0;

  for (int i = 0; i < ADC_AVERAGING_SAMPLES; i++) {
    uint32_t sample = 0;
    if (!readAdcOnce(sample)) {
      continue;
    }

    if (validSamples == 0) {
      firstSample = sample;
    }
    sum += sample;
    if (sample < minValue) minValue = sample;
    if (sample > maxValue) maxValue = sample;
    validSamples++;
  }

  if (validSamples == 0) {
    return filter.value;
  }

  filter.firstSample = static_cast<int>(firstSample);
  filter.minSample = static_cast<int>(minValue);
  filter.maxSample = static_cast<int>(maxValue);
  filter.validSamples = validSamples;

  if ((maxValue - minValue) > static_cast<uint32_t>(ADC_MAX_SAMPLE_SPREAD)) {
    filter.rejectedBatches++;
    return filter.value;
  }

  if (validSamples > 2) {
    sum -= minValue;
    sum -= maxValue;
    validSamples -= 2;
  }

  const int raw = static_cast<int>(sum / static_cast<uint32_t>(validSamples));
  filter.trimmedMean = raw;
  filter.filtered = applyAdcFilter(filter, raw);
  return filter.filtered;
}

void logAdcData(uint32_t nowMs,
                int pot1Raw,
                int pot2Raw,
                float pwm1FrequencyHz,
                float pwm2FrequencyHz) {
  static bool headerPrinted = false;
  if (!ADC_DATA_LOG_ENABLED) {
    return;
  }
  if ((nowMs - lastAdcLogMs) < ADC_DATA_LOG_INTERVAL_MS) {
    return;
  }

  if (!headerPrinted) {
    serialWrite("ms,ch,first,min,max,spread,trimmed,filtered,display_adc,freq_hz,valid_samples,rejected_batches\r\n");
    headerPrinted = true;
  }

  serialPrintf("%lu,A0,%d,%d,%d,%d,%d,%d,%d,%.2f,%d,%lu\r\n",
               (unsigned long)nowMs,
               pot1Filter.firstSample,
               pot1Filter.minSample,
               pot1Filter.maxSample,
               pot1Filter.maxSample - pot1Filter.minSample,
               pot1Filter.trimmedMean,
               pot1Filter.filtered,
               pot1Raw,
               pwm1FrequencyHz,
               pot1Filter.validSamples,
               (unsigned long)pot1Filter.rejectedBatches);
  serialPrintf("%lu,A1,%d,%d,%d,%d,%d,%d,%d,%.2f,%d,%lu\r\n",
               (unsigned long)nowMs,
               pot2Filter.firstSample,
               pot2Filter.minSample,
               pot2Filter.maxSample,
               pot2Filter.maxSample - pot2Filter.minSample,
               pot2Filter.trimmedMean,
               pot2Filter.filtered,
               pot2Raw,
               pwm2FrequencyHz,
               pot2Filter.validSamples,
               (unsigned long)pot2Filter.rejectedBatches);

  lastAdcLogMs = nowMs;
}

DashboardChannel buildChannel(const char *label,
                              const GpioPin &pwmPin,
                              const GpioPin &measurePin,
                              int adcRaw,
                              float commandedFrequencyHz,
                              uint16_t commandedDutyValue,
                              int pwmOutput,
                              const PulseMeasurement &measurement) {
  DashboardChannel ch{};
  ch.label = label;
  ch.pwmPin = pwmPin.name;
  ch.measurePin = measurePin.name;
  ch.adcRaw = adcRaw;
  ch.adcMax = ADC_MAX_VALUE;
  ch.voltage = adcRaw * ADC_REFERENCE_VOLTAGE / ADC_MAX_VALUE;
  ch.commandedFrequencyHz = commandedFrequencyHz;
  ch.minFrequencyHz = PWM_MIN_FREQUENCY_HZ;
  ch.maxFrequencyHz = PWM_MAX_FREQUENCY_HZ;
  ch.pwmOutput = pwmOutput;
  ch.pwmMax = PWM_MAX_VALUE;
  ch.commandedDutyPercent = commandedDutyValue * 100.0f / PWM_MAX_VALUE;
  ch.measurement = measurement;
  ch.inputHigh = readPin(measurePin);
  return ch;
}

DashboardState buildDashboardState(int pot1Raw, int pot2Raw,
                                   float pwm1FrequencyHz, float pwm2FrequencyHz,
                                   int pwm1OutputValue, int pwm2OutputValue,
                                   const PulseMeasurement &m1,
                                   const PulseMeasurement &m2) {
  const uint32_t nowUs = micros32();
  DashboardState s{};
  s.uptimeMs = HAL_GetTick();
  s.pwmEnabled = pwmEnabled;

  s.ch1 = buildChannel("A0", PWM_1_PIN, PWM_1_MEASURE_PIN, pot1Raw,
                       pwm1FrequencyHz, pwm1DutyValue, pwm1OutputValue, m1);
  s.ch2 = buildChannel("A1", PWM_2_PIN, PWM_2_MEASURE_PIN, pot2Raw,
                       pwm2FrequencyHz, pwm2DutyValue, pwm2OutputValue, m2);

  s.canControlId = CAN_CONTROL_ID;
  s.canBaudRate = CAN_BAUD_RATE;
  s.pcHeartbeatId = PC_HEARTBEAT_ID;
  s.teensyHeartbeatId = TEENSY_HEARTBEAT_ID;
  s.heartbeatMagic = HEARTBEAT_MAGIC;
  s.heartbeatTxIntervalMs = HEARTBEAT_TX_INTERVAL_US / 1000;

  s.lastCanCommandName = canCommandName(lastCanCommand);
  s.hasReceivedCommand = canCommandCount > 0;
  s.canCommandCount = canCommandCount;
  s.canInvalidCommandCount = canInvalidCommandCount;
  s.lastCanCommandAgeMs = canCommandCount > 0 ? (nowUs - lastCanCommandUs) / 1000 : 0;

  s.canWatchdogTriggered = canWatchdogTriggered;
  s.canWatchdogTimeoutMs = CAN_WATCHDOG_TIMEOUT_US / 1000;

  s.pcHeartbeatCount = pcHeartbeatCount;
  s.teensyHeartbeatCount = mcuHeartbeatCount;
  s.pcHeartbeatSeen = lastPcHeartbeatUs != 0;
  s.lastPcHeartbeatAgeMs = s.pcHeartbeatSeen ? (nowUs - lastPcHeartbeatUs) / 1000 : 0;
  s.pcHeartbeatAlive = s.pcHeartbeatSeen &&
                       (nowUs - lastPcHeartbeatUs) <= CAN_WATCHDOG_TIMEOUT_US;

  return s;
}

uint32_t absDiffU32(uint32_t a, uint32_t b) {
  return a > b ? a - b : b - a;
}

int absDiffInt(int a, int b) {
  return a > b ? a - b : b - a;
}

bool channelChangedMeaningfully(const DashboardChannel &a,
                                const DashboardChannel &b) {
  return absDiffInt(a.adcRaw, b.adcRaw) >= 16 ||
         absDiffInt(a.pwmOutput, b.pwmOutput) >= 16 ||
         a.inputHigh != b.inputHigh ||
         a.measurement.valid != b.measurement.valid ||
         absDiffU32(a.measurement.highUs, b.measurement.highUs) >= 10 ||
         absDiffU32(a.measurement.periodUs, b.measurement.periodUs) >= 10;
}

bool dashboardChangedMeaningfully(const DashboardState &a,
                                  const DashboardState &b) {
  return a.pwmEnabled != b.pwmEnabled ||
         a.lastCanCommandName != b.lastCanCommandName ||
         a.canCommandCount != b.canCommandCount ||
         a.canInvalidCommandCount != b.canInvalidCommandCount ||
         a.canWatchdogTriggered != b.canWatchdogTriggered ||
         a.pcHeartbeatSeen != b.pcHeartbeatSeen ||
         a.pcHeartbeatAlive != b.pcHeartbeatAlive ||
         a.pcHeartbeatCount != b.pcHeartbeatCount ||
         a.teensyHeartbeatCount != b.teensyHeartbeatCount ||
         absDiffU32(a.lastCanCommandAgeMs, b.lastCanCommandAgeMs) >= 1000 ||
         absDiffU32(a.lastPcHeartbeatAgeMs, b.lastPcHeartbeatAgeMs) >= 1000 ||
         channelChangedMeaningfully(a.ch1, b.ch1) ||
         channelChangedMeaningfully(a.ch2, b.ch2);
}

void SystemClock_Config() {
  RCC_PeriphCLKInitTypeDef periph{};
  periph.PeriphClockSelection = RCC_PERIPHCLK_LPUART1 |
                                RCC_PERIPHCLK_FDCAN |
                                RCC_PERIPHCLK_ADC12;
  periph.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_PCLK1;
  periph.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
  periph.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
    fatal("RCC peripheral clock config failed");
  }

}

void MX_GPIO_Init() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitTypeDef gpio{};

  if (STATUS_LED_ENABLED) {
    setPin(STATUS_LED_PIN, GPIO_PIN_RESET);
    gpio.Pin = STATUS_LED_PIN.pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(STATUS_LED_PIN.port, &gpio);
  }

  if (LCD_DASHBOARD_ENABLED) {
    // HD44780 4-bit: RS, E, D4, D5, D6, D7 (all on GPIOB)
    setPin(LCD_RS_PIN, GPIO_PIN_RESET);
    setPin(LCD_E_PIN,  GPIO_PIN_RESET);
    setPin(LCD_D4_PIN, GPIO_PIN_RESET);
    setPin(LCD_D5_PIN, GPIO_PIN_RESET);
    setPin(LCD_D6_PIN, GPIO_PIN_RESET);
    setPin(LCD_D7_PIN, GPIO_PIN_RESET);

    gpio = {};
    gpio.Pin = LCD_RS_PIN.pin | LCD_E_PIN.pin |
               LCD_D4_PIN.pin | LCD_D5_PIN.pin |
               LCD_D6_PIN.pin | LCD_D7_PIN.pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
  }

  gpio = {};
  gpio.Pin = POT_1_PIN.pin | POT_2_PIN.pin;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio = {};
  gpio.Pin = PWM_1_MEASURE_PIN.pin;
  gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PWM_1_MEASURE_PIN.port, &gpio);

  gpio = {};
  gpio.Pin = PWM_2_MEASURE_PIN.pin;
  gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PWM_2_MEASURE_PIN.port, &gpio);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void MX_ADC1_Init() {
  __HAL_RCC_ADC12_CLK_ENABLE();

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = DISABLE;

  if (HAL_ADC_Init(&hadc1) != HAL_OK) {
    fatal("ADC1 init failed");
  }
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
    fatal("ADC1 calibration failed");
  }
}

void MX_LPUART1_UART_Init() {
  __HAL_RCC_LPUART1_CLK_ENABLE();

  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = SERIAL_BAUD_RATE;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&hlpuart1) != HAL_OK) {
    errorHandler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK) {
    errorHandler();
  }
  serialReady = true;
}

void initPwmTimer(TIM_HandleTypeDef &timer, TIM_TypeDef *instance) {
  const uint32_t timerClockHz = HAL_RCC_GetPCLK1Freq();
  const uint32_t prescaler = timerClockHz >= 1000000U
                                 ? (timerClockHz / 1000000U) - 1U
                                 : 0U;

  timer.Instance = instance;
  timer.Init.Prescaler = prescaler;
  timer.Init.CounterMode = TIM_COUNTERMODE_UP;
  timer.Init.Period = timerPeriodFromFrequency(PWM_MIN_FREQUENCY_HZ);
  timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_PWM_Init(&timer) != HAL_OK) {
    fatal("TIM PWM init failed");
  }
}

void configurePwmChannel(TIM_HandleTypeDef &timer, uint32_t channel) {
  TIM_OC_InitTypeDef config{};
  config.OCMode = TIM_OCMODE_PWM1;
  config.Pulse = 0;
  config.OCPolarity = TIM_OCPOLARITY_HIGH;
  config.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&timer, &config, channel) != HAL_OK) {
    fatal("TIM PWM channel config failed");
  }
  if (HAL_TIM_PWM_Start(&timer, channel) != HAL_OK) {
    fatal("TIM PWM start failed");
  }
}

void configurePwmGpio(TIM_HandleTypeDef *htim) {
  GPIO_InitTypeDef gpio{};

  if (htim->Instance == TIM2) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = PWM_2_PIN.pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(PWM_2_PIN.port, &gpio);
  } else if (htim->Instance == TIM3) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = PWM_1_PIN.pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(PWM_1_PIN.port, &gpio);
  }
}

void MX_TIM2_Init() {
  __HAL_RCC_TIM2_CLK_ENABLE();
  initPwmTimer(htim2, TIM2);
  configurePwmGpio(&htim2);
  configurePwmChannel(htim2, TIM_CHANNEL_3);
}

void MX_TIM3_Init() {
  __HAL_RCC_TIM3_CLK_ENABLE();
  initPwmTimer(htim3, TIM3);
  configurePwmGpio(&htim3);
  configurePwmChannel(htim3, TIM_CHANNEL_1);
}

void MX_FDCAN1_Init() {
  __HAL_RCC_FDCAN_CLK_ENABLE();

  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 2;
  hfdcan1.Init.NominalSyncJumpWidth = 2;
  hfdcan1.Init.NominalTimeSeg1 = 13;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.DataPrescaler = 2;
  hfdcan1.Init.DataSyncJumpWidth = 2;
  hfdcan1.Init.DataTimeSeg1 = 13;
  hfdcan1.Init.DataTimeSeg2 = 2;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
    fatal("FDCAN1 init failed");
  }

  FDCAN_FilterTypeDef filter{};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_DUAL;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = CAN_CONTROL_ID;
  filter.FilterID2 = PC_HEARTBEAT_ID;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) {
    fatal("FDCAN1 filter config failed");
  }
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK) {
    fatal("FDCAN1 global filter config failed");
  }
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
    fatal("FDCAN1 start failed");
  }
}

void MX_SPI1_Init() {
  __HAL_RCC_SPI1_CLK_ENABLE();

  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

  if (HAL_SPI_Init(&hspi1) != HAL_OK) {
    fatal("SPI1 init failed");
  }
}

void setup() {
  HAL_Init();
  MX_GPIO_Init();

  if (STATUS_LED_ENABLED) {
    setPin(STATUS_LED_PIN, GPIO_PIN_SET);
  }
  MX_LPUART1_UART_Init();

  SystemClock_Config();

  if (ENABLE_ADC_INPUTS) {
    MX_ADC1_Init();
  }
  if (ENABLE_PWM_OUTPUTS) {
    MX_TIM2_Init();
    MX_TIM3_Init();
  }
  if (ENABLE_FDCAN) {
    MX_FDCAN1_Init();
  }
  if (LCD_DASHBOARD_ENABLED) {
    MX_SPI1_Init();
    if (!lcd_dashboard::init(hspi1)) {
      fatal("LCD dashboard init failed");
    }
  }

  dashboard::setOutput(serialWrite, serialPrintf);

  updatePwm(htim3, TIM_CHANNEL_1, PWM_MIN_FREQUENCY_HZ, lastPwm1FrequencyHz, 0);
  updatePwm(htim2, TIM_CHANNEL_3, PWM_MIN_FREQUENCY_HZ, lastPwm2FrequencyHz, 0);
}

void loop() {
  if (ENABLE_FDCAN) {
    readCanCommands();
    sendMcuHeartbeat();
  }

  if (pwmEnabled &&
      (lastPcHeartbeatUs == 0 || (micros32() - lastPcHeartbeatUs) > CAN_WATCHDOG_TIMEOUT_US)) {
    pwmEnabled = false;
    canWatchdogTriggered = true;
  }

  const int pot1Raw = readAdcChannel(ADC_CHANNEL_1, pot1Filter);
  const int pot2Raw = readAdcChannel(ADC_CHANNEL_2, pot2Filter);
  const float pwm1FrequencyHz = mapAdcToFrequencyHz(pot1Raw);
  const float pwm2FrequencyHz = mapAdcToFrequencyHz(pot2Raw);

  const uint16_t pwm1OutputValue = pwmEnabled ? pwm1DutyValue : 0;
  const uint16_t pwm2OutputValue = pwmEnabled ? pwm2DutyValue : 0;

  updatePwm(htim3, TIM_CHANNEL_1, pwm1FrequencyHz, lastPwm1FrequencyHz, pwm1OutputValue);
  updatePwm(htim2, TIM_CHANNEL_3, pwm2FrequencyHz, lastPwm2FrequencyHz, pwm2OutputValue);
  if (STATUS_LED_ENABLED) {
    setPin(STATUS_LED_PIN, pwmEnabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }

  const PulseMeasurement pwm1Measurement = readPulseMeasurement(pwm1Capture);
  const PulseMeasurement pwm2Measurement = readPulseMeasurement(pwm2Capture);
  sendPulseTelemetry(pwm1FrequencyHz, pwm2FrequencyHz, pwm1Measurement, pwm2Measurement);

  const uint32_t nowMs = HAL_GetTick();
  logAdcData(nowMs, pot1Raw, pot2Raw, pwm1FrequencyHz, pwm2FrequencyHz);

  const bool serialDashboardDue = DASHBOARD_ENABLED &&
                                  (nowMs - lastDashboardRenderMs) >= READ_INTERVAL_MS;
  const bool lcdDashboardDue = LCD_DASHBOARD_ENABLED &&
                               (nowMs - lastLcdDashboardRenderMs) >= LCD_DASHBOARD_INTERVAL_MS;

  if (serialDashboardDue || lcdDashboardDue) {
    const DashboardState state = buildDashboardState(
        pot1Raw, pot2Raw,
        pwm1FrequencyHz, pwm2FrequencyHz,
        pwm1OutputValue, pwm2OutputValue,
        pwm1Measurement, pwm2Measurement);

    if (serialDashboardDue &&
        (!hasRenderedDashboard ||
         dashboardChangedMeaningfully(state, lastRenderedDashboard))) {
      dashboard::render(state);
      lastRenderedDashboard = state;
      hasRenderedDashboard = true;
      lastDashboardRenderMs = nowMs;
    }

    if (lcdDashboardDue &&
        (!hasRenderedLcdDashboard ||
         dashboardChangedMeaningfully(state, lastRenderedLcdDashboard))) {
      lcd_dashboard::render(state);
      lastRenderedLcdDashboard = state;
      hasRenderedLcdDashboard = true;
      lastLcdDashboardRenderMs = nowMs;
    }
  }
}

}  // namespace

int main() {
  setup();
  while (true) {
    loop();
  }
}

extern "C" void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM2) {
    __HAL_RCC_TIM2_CLK_ENABLE();
  } else if (htim->Instance == TIM3) {
    __HAL_RCC_TIM3_CLK_ENABLE();
  }
}

extern "C" void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  if (huart->Instance != LPUART1) {
    return;
  }

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_LPUART1_CLK_ENABLE();

  GPIO_InitTypeDef gpio{};
  gpio.Pin = LPUART1_TX_PIN.pin | LPUART1_RX_PIN.pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF12_LPUART1;
  HAL_GPIO_Init(GPIOA, &gpio);
}

extern "C" void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *hfdcan) {
  if (hfdcan->Instance != FDCAN1) {
    return;
  }

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_FDCAN_CLK_ENABLE();

  GPIO_InitTypeDef gpio{};
  gpio.Pin = FDCAN1_RX_PIN.pin | FDCAN1_TX_PIN.pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF9_FDCAN1;
  HAL_GPIO_Init(GPIOA, &gpio);
}

extern "C" void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi) {
  if (hspi->Instance != SPI1) {
    return;
  }

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();

  GPIO_InitTypeDef gpio{};
  gpio.Pin = LCD_SPI_SCK_PIN.pin | LCD_SPI_MISO_PIN.pin | LCD_SPI_MOSI_PIN.pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &gpio);
}

extern "C" void EXTI9_5_IRQHandler() {
  HAL_GPIO_EXTI_IRQHandler(PWM_2_MEASURE_PIN.pin);
}

extern "C" void EXTI15_10_IRQHandler() {
  HAL_GPIO_EXTI_IRQHandler(PWM_1_MEASURE_PIN.pin);
}

extern "C" void SysTick_Handler() {
  HAL_IncTick();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == PWM_1_MEASURE_PIN.pin) {
    updatePulseCapture(pwm1Capture, PWM_1_MEASURE_PIN);
  } else if (GPIO_Pin == PWM_2_MEASURE_PIN.pin) {
    updatePulseCapture(pwm2Capture, PWM_2_MEASURE_PIN);
  }
}
