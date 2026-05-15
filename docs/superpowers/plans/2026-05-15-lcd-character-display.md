# 4×20 캐릭터 LCD (HD44780) 통합 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 기존 ILI9488 SPI LCD 코드를 제거하고 HD44780 4-bit 병렬 인터페이스 기반 4×20 캐릭터 LCD 드라이버로 교체하여 PWM/CAN 운용 상태를 항상 표시한다.

**Architecture:** 저수준 `hd44780` 드라이버(GPIO 비트뱅, DWT 기반 µs 지연)와 고수준 `lcd_dashboard` 모듈(formatting + 행 단위 diff 렌더)로 분리. main.cpp는 SPI 인프라를 제거하고 GPIO 6핀(PB11/PB12/PB13/PB14/PB15/PB2)을 출력으로 초기화.

**Tech Stack:** C++17, STM32Cube HAL, PlatformIO (`pio run -e nucleo_g474re`), STM32G474RE @ 170MHz

**Reference Docs:**
- 디자인 스펙: `docs/superpowers/specs/2026-05-15-lcd-character-display-design.md`
- 하드웨어 결선: `docs/hardware/lcd-wiring.md`

---

## File Structure

| 파일 | 작업 | 책임 |
|---|---|---|
| `include/pins.h` | 수정 | LCD 6핀 추가, SPI/LCD_CS/DC/RST 핀 제거 |
| `include/system_config.h` | 수정 | `LCD_DASHBOARD_ENABLED=true`, `STATUS_LED_ENABLED=true` |
| `include/hd44780.h` | 신규 | HD44780 4-bit 드라이버 공개 API |
| `src/hd44780.cpp` | 신규 | GPIO 비트뱅, init 시퀀스, `delayUs` (DWT CYCCNT) |
| `include/lcd_dashboard.h` | 수정 | `init()` 시그니처에서 SPI 핸들 제거 |
| `src/lcd_dashboard.cpp` | 재작성 | ILI9488 코드 전부 제거, hd44780 호출 + 행별 diff |
| `src/main.cpp` | 수정 | SPI1 init/MspInit 제거, HD44780 GPIO 초기화, 변경 게이트 제거 |

---

## Phase 1: HD44780 드라이버 기반 구축

### Task 1: `pins.h`에 HD44780 핀 정의 추가

**Files:**
- Modify: `include/pins.h`

- [ ] **Step 1: 파일 끝에 HD44780 핀 6개 추가** (기존 LCD SPI 정의는 일단 그대로 둠 — 단계 8에서 제거)

`include/pins.h` 파일 끝(line 32 이후)에 추가:

```cpp
static const GpioPin LCD_RS_PIN{GPIOB, GPIO_PIN_11, "PB11/LCD_RS"};
static const GpioPin LCD_E_PIN {GPIOB, GPIO_PIN_12, "PB12/LCD_E"};
static const GpioPin LCD_D4_PIN{GPIOB, GPIO_PIN_13, "PB13/LCD_D4"};
static const GpioPin LCD_D5_PIN{GPIOB, GPIO_PIN_14, "PB14/LCD_D5"};
static const GpioPin LCD_D6_PIN{GPIOB, GPIO_PIN_15, "PB15/LCD_D6"};
static const GpioPin LCD_D7_PIN{GPIOB, GPIO_PIN_2,  "PB2/LCD_D7"};
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공 (추가만 했으므로 영향 없음)

- [ ] **Step 3: Commit**

```
git add include/pins.h
git commit -m "Add HD44780 pin definitions to pins.h"
```

---

### Task 2: `hd44780.h` 신규 작성

**Files:**
- Create: `include/hd44780.h`

- [ ] **Step 1: 헤더 파일 생성**

`include/hd44780.h` 전체 내용:

```cpp
#pragma once

#include <stdint.h>

namespace hd44780 {

// 4-bit 모드 초기화. GPIO 출력 모드는 호출 측이 미리 init.
// power-on 후 ≥40ms 지연을 내부에서 보장.
bool init();

void clear();                                   // 0x01 + 1.6ms
void home();                                    // 0x02 + 1.6ms
void setCursor(uint8_t col, uint8_t row);       // row 0~3, col 0~19
void writeChar(char c);                         // RS=1
void writeString(const char *s);
void writePadded(const char *s, uint8_t width); // s 출력 후 width까지 공백

// 보조: 마이크로초 단위 busy-wait (DWT 기반)
void delayUs(uint32_t us);

}  // namespace hd44780
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공 (선언만 추가, 구현 없음)

- [ ] **Step 3: Commit**

```
git add include/hd44780.h
git commit -m "Add hd44780 driver header"
```

---

### Task 3: `hd44780.cpp` 골격 — `delayUs` + `writeNibble`

**Files:**
- Create: `src/hd44780.cpp`

- [ ] **Step 1: 파일 생성**

`src/hd44780.cpp` 전체 내용:

```cpp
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
  delayUs(1);                 // ≥230ns 보장 (여유로 1µs)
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
  delayUs(50);                // 일반 명령/데이터 37µs + 여유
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

// 나머지 함수는 다음 Task에서 추가
bool init()                                   { return false; }
void clear()                                  {}
void home()                                   {}
void setCursor(uint8_t, uint8_t)              {}
void writeChar(char)                          {}
void writeString(const char *)                {}
void writePadded(const char *, uint8_t)       {}

}  // namespace hd44780
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공. (`writeCommand`, `writeData`, `pulseE` 등이 익명 namespace에 있고 `init()` 등에서 호출 안 해서 미사용 경고가 날 수 있음 → 다음 Task에서 사용 시작하므로 무시)

만약 미사용 경고가 `-Werror`로 에러로 승격되면 일시적으로 `[[maybe_unused]]` 어노테이션 추가:
```cpp
[[maybe_unused]] void writeCommand(uint8_t cmd) { writeByte(cmd, false); }
```

- [ ] **Step 3: Commit**

```
git add src/hd44780.cpp
git commit -m "Add hd44780.cpp skeleton with delayUs and nibble writer"
```

---

### Task 4: HD44780 init 시퀀스 구현

**Files:**
- Modify: `src/hd44780.cpp`

- [ ] **Step 1: `init()` 함수 본문 교체**

`src/hd44780.cpp`에서 `bool init() { return false; }`를 다음으로 교체:

```cpp
bool init() {
  enableDwt();

  // 안전한 초기 상태
  writePin(LCD_RS_PIN, GPIO_PIN_RESET);
  writePin(LCD_E_PIN, GPIO_PIN_RESET);

  // Power-on 후 VDD ≥ 4.5V 안정화 대기
  HAL_Delay(50);              // ≥40ms

  // HD44780 4-bit 모드 진입 시퀀스 (high nibble만)
  writePin(LCD_RS_PIN, GPIO_PIN_RESET);
  writeNibble(0x3);
  HAL_Delay(5);               // ≥4.1ms

  writeNibble(0x3);
  delayUs(150);               // ≥100µs

  writeNibble(0x3);
  delayUs(150);

  writeNibble(0x2);           // 4-bit 모드로 전환
  delayUs(150);

  // 이제부터 8-bit 명령을 두 nibble로 송신
  writeCommand(0x28);         // function set: 4-bit, 2-line, 5x8 dots
  writeCommand(0x08);         // display off
  writeCommand(0x01);         // clear display
  HAL_Delay(2);               // ≥1.52ms
  writeCommand(0x06);         // entry mode: increment, no shift
  writeCommand(0x0C);         // display on, cursor off, blink off

  return true;
}
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 3: Commit**

```
git add src/hd44780.cpp
git commit -m "Implement HD44780 4-bit init sequence"
```

---

### Task 5: `writeChar` + `setCursor` 구현

**Files:**
- Modify: `src/hd44780.cpp`

- [ ] **Step 1: 두 함수 본문 교체**

`writeChar`와 `setCursor`의 빈 구현을 다음으로 교체:

```cpp
void setCursor(uint8_t col, uint8_t row) {
  // 4×20 LCD DDRAM 행별 시작 주소
  static const uint8_t ROW_BASE[4] = {0x00, 0x40, 0x14, 0x54};
  if (row > 3) row = 3;
  if (col > 19) col = 19;
  writeCommand(0x80 | (ROW_BASE[row] + col));
}

void writeChar(char c) {
  writeData(static_cast<uint8_t>(c));
}
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 3: Commit**

```
git add src/hd44780.cpp
git commit -m "Implement HD44780 writeChar and setCursor"
```

---

### Task 6: `clear` / `home` / `writeString` / `writePadded` 구현

**Files:**
- Modify: `src/hd44780.cpp`

- [ ] **Step 1: 네 함수 본문 교체**

해당 함수들의 빈 구현을 다음으로 교체:

```cpp
void clear() {
  writeCommand(0x01);
  HAL_Delay(2);               // ≥1.52ms
}

void home() {
  writeCommand(0x02);
  HAL_Delay(2);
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
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 3: Commit**

```
git add src/hd44780.cpp
git commit -m "Implement HD44780 clear/home/writeString/writePadded"
```

---

## Phase 2: `lcd_dashboard` 모듈 재작성

### Task 7: `lcd_dashboard.h` 시그니처 변경

**Files:**
- Modify: `include/lcd_dashboard.h`

- [ ] **Step 1: 파일 전체 교체**

`include/lcd_dashboard.h` 내용:

```cpp
#pragma once

#include "dashboard.h"

namespace lcd_dashboard {

bool init();                                // 정적 라벨까지 그리고 g_ready=true
bool isReady();
void render(const DashboardState &state);   // 200ms 시간 게이트 + 행별 diff

}  // namespace lcd_dashboard
```

> 이 시점에서 main.cpp는 여전히 `lcd_dashboard::init(hspi1)`을 호출하므로 빌드가 깨짐. 같은 Task의 Step 2~3에서 `lcd_dashboard.cpp`도 함께 교체하면 main.cpp 호출만 남는데, Task 11에서 main.cpp 수정 시까지는 빌드가 안 될 수 있음. 이를 회피하려면 Phase 2 전체를 단일 커밋으로 묶거나, 임시로 `bool init(SPI_HandleTypeDef &) { return init(); }` 오버로드를 lcd_dashboard.cpp 끝에 두는 방법이 있음.

- [ ] **Step 2: 임시 호환 어댑터 추가** (Phase 2 진행 중 빌드 유지용)

`include/lcd_dashboard.h`에 한 줄 추가:

```cpp
#pragma once

#include "dashboard.h"
#include "stm32g4xx_hal.h"      // SPI_HandleTypeDef forward용

namespace lcd_dashboard {

bool init();
bool init(SPI_HandleTypeDef &);             // [임시] Task 11에서 제거
bool isReady();
void render(const DashboardState &state);

}  // namespace lcd_dashboard
```

- [ ] **Step 3: 빌드 검증** — `lcd_dashboard.cpp`가 아직 옛 ILI9488 구현이라 함수 충돌이 날 수 있음. Task 8에서 cpp 교체 시 해소되므로 commit 보류.

빌드를 확인만 (실패 예상):
```
pio run -e nucleo_g474re
```
Expected: 컴파일 에러 (lcd_dashboard.cpp의 옛 `init(SPI_HandleTypeDef&)` 시그니처와 헤더의 새 시그니처가 충돌하지 않더라도, 다음 Task에서 cpp를 통째로 갈아치움)

> **이 Task는 commit 하지 말고 Task 8과 묶어서 commit.**

---

### Task 8: `lcd_dashboard.cpp` 전체 재작성

**Files:**
- Modify: `src/lcd_dashboard.cpp` (파일 전체 교체)

- [ ] **Step 1: 파일 전체를 다음 내용으로 교체**

`src/lcd_dashboard.cpp` 전체 내용:

```cpp
#include "lcd_dashboard.h"

#include "hd44780.h"
#include "system_config.h"
#include "stm32g4xx_hal.h"

#include <stdio.h>
#include <string.h>

namespace lcd_dashboard {

namespace {

bool g_ready = false;
char g_prevRow[4][21] = {{0}};                 // 직전 출력 캐시 (20자 + null)
uint32_t g_lastRenderMs = 0;
uint8_t g_heartbeatIdx = 0;
constexpr char HEARTBEAT[] = "|/-\\";          // 4글자

void formatMeasField(char *out, const PulseMeasurement &m) {
  if (!m.valid || m.periodUs == 0) {
    memcpy(out, "   --", 6);                   // 5자 + null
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
  // "PWM:" + 3 + " " + "CAN:" + 2 + 5칸 공백 + 1칸 heartbeat = 20
  snprintf(out, 21, "PWM:%s CAN:%s     %c", pwm, can, heartbeat);
}

void formatChannelRow(char *out, int idx, const DashboardChannel &ch) {
  int freq = static_cast<int>(ch.commandedFrequencyHz + 0.5f);
  if (freq < 0)     freq = 0;
  if (freq > 99999) freq = 99999;
  float duty = ch.commandedDutyPercent;
  if (duty < 0.0f)   duty = 0.0f;
  if (duty > 100.0f) duty = 100.0f;
  // "CH" + 1 + ":" + 5 + "Hz" + " " + 5 + "%" + 2칸 패드 = 20
  snprintf(out, 21, "CH%d:%5dHz %5.1f%%  ", idx, freq, duty);
}

void formatMeasureRow(char *out, const DashboardState &s) {
  char m1[6];
  char m2[6];
  formatMeasField(m1, s.ch1.measurement);
  formatMeasField(m2, s.ch2.measurement);
  // "M1:" + 5 + " " + "M2:" + 5 + 3칸 패드 = 20
  snprintf(out, 21, "M1:%s M2:%s   ", m1, m2);
}

void renderStaticLabels() {
  // 모든 행을 공백으로 채워 잔존 글자 제거 후, 라벨만 그려둠.
  // 이후 render()가 첫 호출에서 prevRow와 비교하여 모든 행을 새로 씀.
  hd44780::clear();
  // 정적 라벨은 굳이 따로 안 그려도 됨 — render() 첫 호출에서 모두 그려짐.
  // 캐시를 비워둠으로써 첫 render에서 4행 모두 갱신 보장.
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

// [임시] Phase 3에서 제거 — main.cpp 호출 변경 후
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
      // writeString을 쓰면 null 만나면 멈추므로, snprintf 결과의 정확한 20자 출력 보장
      for (int c = 0; c < 20; ++c) {
        hd44780::writeChar(row[r][c]);
      }
      memcpy(g_prevRow[r], row[r], 21);
    }
  }
}

}  // namespace lcd_dashboard
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공. main.cpp의 `lcd_dashboard::init(hspi1)` 호출이 임시 어댑터 `init(SPI_HandleTypeDef&)`로 매칭됨.

- [ ] **Step 3: Commit** (Task 7과 8을 묶어서)

```
git add include/lcd_dashboard.h src/lcd_dashboard.cpp
git commit -m "Rewrite lcd_dashboard for HD44780 4x20 character LCD"
```

---

## Phase 3: main.cpp 통합 + SPI 정리

### Task 9: main.cpp의 HD44780 GPIO 초기화 추가

**Files:**
- Modify: `src/main.cpp` (lines 764~782 영역)

- [ ] **Step 1: 기존 LCD CS/DC/RST GPIO init 블록을 HD44780 6핀 초기화로 교체**

`src/main.cpp` line 764~782의 다음 블록:

```cpp
  if (LCD_DASHBOARD_ENABLED) {
    setPin(LCD_CS_PIN, GPIO_PIN_SET);
    setPin(LCD_DC_PIN, GPIO_PIN_SET);
    setPin(LCD_RST_PIN, GPIO_PIN_SET);

    gpio = {};
    gpio.Pin = LCD_CS_PIN.pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(LCD_CS_PIN.port, &gpio);

    gpio = {};
    gpio.Pin = LCD_DC_PIN.pin | LCD_RST_PIN.pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
  }
```

을 다음으로 교체:

```cpp
  if (LCD_DASHBOARD_ENABLED) {
    // HD44780 4-bit: RS, E, D4, D5, D6, D7 (모두 GPIOB)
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
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 3: Commit**

```
git add src/main.cpp
git commit -m "Init HD44780 GPIO pins in MX_GPIO_Init"
```

---

### Task 10: main.cpp의 LCD init 호출 변경

**Files:**
- Modify: `src/main.cpp` (lines 1019~1024)

- [ ] **Step 1: SPI1 init과 init(hspi1) 호출 제거**

`src/main.cpp` line 1019~1024의:

```cpp
  if (LCD_DASHBOARD_ENABLED) {
    MX_SPI1_Init();
    if (!lcd_dashboard::init(hspi1)) {
      fatal("LCD dashboard init failed");
    }
  }
```

을 다음으로 교체:

```cpp
  if (LCD_DASHBOARD_ENABLED) {
    if (!lcd_dashboard::init()) {
      fatal("LCD dashboard init failed");
    }
  }
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공. (`MX_SPI1_Init`은 정의되어 있지만 호출 안 함 → 미사용 경고 가능. Task 12에서 제거)

- [ ] **Step 3: Commit**

```
git add src/main.cpp
git commit -m "Switch lcd_dashboard::init call to no-arg signature"
```

---

### Task 11: `lcd_dashboard.h`/`.cpp`에서 임시 SPI 어댑터 제거

**Files:**
- Modify: `include/lcd_dashboard.h`
- Modify: `src/lcd_dashboard.cpp`

- [ ] **Step 1: 헤더에서 임시 오버로드 제거**

`include/lcd_dashboard.h`를 다음으로 교체:

```cpp
#pragma once

#include "dashboard.h"

namespace lcd_dashboard {

bool init();
bool isReady();
void render(const DashboardState &state);

}  // namespace lcd_dashboard
```

- [ ] **Step 2: cpp에서 임시 오버로드 제거**

`src/lcd_dashboard.cpp`에서 다음 블록 제거:

```cpp
// [임시] Phase 3에서 제거 — main.cpp 호출 변경 후
bool init(SPI_HandleTypeDef &) {
  return init();
}
```

cpp 상단의 `#include "stm32g4xx_hal.h"`는 `HAL_GetTick()`에 필요하므로 유지.

- [ ] **Step 3: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 4: Commit**

```
git add include/lcd_dashboard.h src/lcd_dashboard.cpp
git commit -m "Remove temporary SPI adapter from lcd_dashboard"
```

---

### Task 12: main.cpp에서 SPI1 인프라 전체 제거

**Files:**
- Modify: `src/main.cpp` (lines 23, 975~995, 1148~1163)

- [ ] **Step 1: `SPI_HandleTypeDef hspi1;` 선언 제거** (line 23)

해당 라인 1줄 삭제.

- [ ] **Step 2: `MX_SPI1_Init()` 함수 정의 전체 제거** (line 975~995 영역)

`void MX_SPI1_Init() { ... }` 함수 블록 전체 삭제.

- [ ] **Step 3: `HAL_SPI_MspInit()` 함수 정의 전체 제거** (line 1148~1163 영역)

`extern "C" void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi) { ... }` 함수 블록 전체 삭제.

- [ ] **Step 4: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공. SPI 관련 심볼이 아무 데서도 참조 안 되므로 링크 OK.

- [ ] **Step 5: Commit**

```
git add src/main.cpp
git commit -m "Remove SPI1 init/MspInit infrastructure from main.cpp"
```

---

### Task 13: `pins.h`에서 옛 LCD/SPI 핀 정의 제거

**Files:**
- Modify: `include/pins.h`

- [ ] **Step 1: 다음 6개 정의 삭제** (lines 21~26)

```cpp
static const GpioPin LCD_SPI_SCK_PIN{GPIOA, GPIO_PIN_5, "PA5/D13/SPI1_SCK"};
static const GpioPin LCD_SPI_MISO_PIN{GPIOA, GPIO_PIN_6, "PA6/D12/SPI1_MISO"};
static const GpioPin LCD_SPI_MOSI_PIN{GPIOA, GPIO_PIN_7, "PA7/D11/SPI1_MOSI"};
static const GpioPin LCD_CS_PIN{GPIOA, GPIO_PIN_4, "PA4/D10/LCD_CS"};
static const GpioPin LCD_DC_PIN{GPIOB, GPIO_PIN_0, "PB0/LCD_DC"};
static const GpioPin LCD_RST_PIN{GPIOB, GPIO_PIN_1, "PB1/LCD_RST"};
```

전부 제거.

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공. 이 핀들은 main.cpp에서 더 이상 참조 안 됨 (Task 9, 12에서 정리됨).

- [ ] **Step 3: Commit**

```
git add include/pins.h
git commit -m "Remove obsolete LCD SPI pin definitions"
```

---

### Task 14: `system_config.h` 플래그 갱신

**Files:**
- Modify: `include/system_config.h`

- [ ] **Step 1: 두 플래그 변경**

`include/system_config.h`의 다음 두 줄:

```cpp
constexpr bool LCD_DASHBOARD_ENABLED = false;
...
constexpr bool STATUS_LED_ENABLED = !LCD_DASHBOARD_ENABLED;
```

을 다음으로 변경:

```cpp
constexpr bool LCD_DASHBOARD_ENABLED = true;
...
constexpr bool STATUS_LED_ENABLED = true;
```

- [ ] **Step 2: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 3: Commit**

```
git add include/system_config.h
git commit -m "Enable LCD dashboard and decouple status LED flag"
```

---

### Task 15: render() 호출에서 변경 게이트 제거

**Files:**
- Modify: `src/main.cpp` (lines 1086~1093 영역)

> 이유: `dashboardChangedMeaningfully()`는 raw ADC 변동에 너무 민감해서 사실상 매번 통과 → LCD 측 자체 시간 게이트(200ms)가 이미 있으므로 외부 게이트 불필요. 렌더 시 200ms 주기 보장이 더 중요.

- [ ] **Step 1: 게이트 제거**

`src/main.cpp` line 1086~1093의:

```cpp
    if (lcdDashboardDue &&
        (!hasRenderedLcdDashboard ||
         dashboardChangedMeaningfully(state, lastRenderedLcdDashboard))) {
      lcd_dashboard::render(state);
      lastRenderedLcdDashboard = state;
      hasRenderedLcdDashboard = true;
      lastLcdDashboardRenderMs = nowMs;
    }
```

을 다음으로 교체:

```cpp
    if (lcdDashboardDue) {
      lcd_dashboard::render(state);
      lastRenderedLcdDashboard = state;
      hasRenderedLcdDashboard = true;
      lastLcdDashboardRenderMs = nowMs;
    }
```

> 만약 `hasRenderedLcdDashboard` / `lastRenderedLcdDashboard` 변수가 `dashboardChangedMeaningfully` 외에서 안 쓰인다면 함께 정리 가능. 현 시점엔 다른 곳에서 참조될 수 있으므로 유지.

- [ ] **Step 2: 다른 참조 확인**

```
grep -n "hasRenderedLcdDashboard\|lastRenderedLcdDashboard" src/main.cpp
```

Expected: 위에서 수정한 블록 외에는 변수 선언/초기화 라인만 검색됨. 제거 가능 여부 판단.

- [ ] **Step 3: 빌드 검증**

```
pio run -e nucleo_g474re
```

Expected: 빌드 성공.

- [ ] **Step 4: Commit**

```
git add src/main.cpp
git commit -m "Render LCD dashboard unconditionally on time interval"
```

---

## Phase 4: 검증

### Task 16: 펌웨어 업로드 + 하드웨어 부팅 검증

**Files:**
- 없음 (하드웨어 작업)

**선행 조건:** `docs/hardware/lcd-wiring.md` 8장 "조립 시 체크리스트 — 전원 인가 전 점검" 완료.

- [ ] **Step 1: 펌웨어 업로드**

```
pio run -e nucleo_g474re --target upload
```

Expected: ST-LINK 통해 업로드 성공, MCU 리셋 후 펌웨어 시작.

- [ ] **Step 2: 시리얼 모니터 켜고 부트 로그 확인**

```
pio device monitor -e nucleo_g474re
```

Expected: `LCD dashboard init failed` 메시지가 **나오지 않아야 함** (init 실패 시 fatal로 멈춤).

- [ ] **Step 3: LCD 화면 시각 검증** — `docs/hardware/lcd-wiring.md` 8장 "펌웨어 부팅 후" 체크리스트 수행

- [ ] 부트 후 1초 이내 정적 라벨 + 채널/측정값 표시
- [ ] Row 0 우측 끝(Col 19)에서 하트비트 회전 (`|` → `/` → `-` → `\`, 약 200ms 간격)
- [ ] PWM 활성/비활성 시 Row 0 `PWM:ON ` / `PWM:OFF` 변화
- [ ] CAN 수신 시 `CAN:OK`, 워치독 시 `CAN:WD`, 미수신 시 `CAN:--`
- [ ] POT1/POT2 회전 시 Row 1/Row 2의 듀티값 변화

- [ ] **Step 4: 트러블슈팅 가이드 (실패 시)**

| 증상 | 점검 |
|---|---|
| 백라이트만 켜지고 글자 없음 | V0 콘트라스트 가변저항 조정 |
| 검은 사각형만 보임 | V0를 시계방향으로 살짝 돌려 콘트라스트 낮춤 |
| 글자 깨져 보임 | E 펄스 타이밍 (오실로스코프), TXS0108E 결선, 4-bit init 시퀀스 |
| 첫 줄 끝 하트비트 안 돌아감 | render() 호출 안 됨 → loop()에서 `lcdDashboardDue` 로직 확인 |
| 화면 일부 칸만 갱신 | snprintf 출력 길이가 20보다 짧을 가능성 — 포맷 문자열 패딩 재확인 |

---

### Task 17: 동작/안정성 회귀 검증

**Files:**
- 없음 (하드웨어 작업)

- [ ] **Step 1: 채널 동작 검증** — `docs/superpowers/specs/2026-05-15-lcd-character-display-design.md` "테스트 계획 — 동작 검증" 항목 전부 수행

- [ ] PWM 측정 핀(PA10/PB5)으로 알려진 주파수 신호 입력 시 Row 3 측정값이 Row 1/2 설정값과 ±1Hz 일치

- [ ] **Step 2: 안정성 검증**

- [ ] 30분 연속 동작 후 화면 깨짐 없음
- [ ] CAN 메시지 폭주 시 LCD 200ms 갱신 유지
- [ ] PWM 변경 직후 LCD 200ms 이내 반영
- [ ] 시리얼 CSV 로그(`ADC_DATA_LOG_ENABLED=true`)와 LCD 동시 동작 정상

- [ ] **Step 3: 회귀 검증**

- [ ] FDCAN1 송수신 정상 (TX/RX 카운터 증가)
- [ ] PWM 출력 파형 정상 (오실로스코프)
- [ ] LPUART1 시리얼 로그 정상

- [ ] **Step 4: 문제 발견 시 디버그 후 fix 커밋**

이슈 발생하면 별도 fix 커밋으로 처리. 메시지 prefix는 `Fix:` 권장.

---

## 완료 기준

- [ ] 16개 Task 모두 커밋 완료 (Phase 1~3)
- [ ] Task 16 부트 검증 모든 항목 PASS
- [ ] Task 17 동작/안정성/회귀 검증 모든 항목 PASS
- [ ] `git log --oneline` 으로 작업 흐름 한눈에 확인 가능
- [ ] `pio run -e nucleo_g474re` 클린 빌드 성공 (warning 0)

---

## 부록: 주요 파일 최종 상태 요약

### `include/pins.h` 변경 후 LCD 관련 부분
- 신규: `LCD_RS_PIN`, `LCD_E_PIN`, `LCD_D4_PIN`~`LCD_D7_PIN` (PB11/12/13/14/15/PB2)
- 제거: `LCD_SPI_SCK_PIN`, `LCD_SPI_MISO_PIN`, `LCD_SPI_MOSI_PIN`, `LCD_CS_PIN`, `LCD_DC_PIN`, `LCD_RST_PIN`

### `src/main.cpp` 주요 변경
- `SPI_HandleTypeDef hspi1` 제거
- `MX_SPI1_Init()` 함수 제거
- `HAL_SPI_MspInit()` 함수 제거
- `MX_GPIO_Init()` 내 LCD GPIO 초기화 → HD44780 6핀으로 교체
- `setup()` 내 `MX_SPI1_Init()` + `lcd_dashboard::init(hspi1)` → `lcd_dashboard::init()`
- `loop()` 내 LCD 렌더 게이트에서 `dashboardChangedMeaningfully` 제거

### 신규 파일
- `include/hd44780.h` — 4-bit LCD 드라이버 API
- `src/hd44780.cpp` — 비트뱅 구현 + DWT delayUs

### 변경 후 모듈 의존성
```
main.cpp ──→ lcd_dashboard.h ──→ dashboard.h
              │
              ↓
        lcd_dashboard.cpp ──→ hd44780.h
                              │
                              ↓
                        hd44780.cpp ──→ pins.h, stm32g4xx_hal.h
```
