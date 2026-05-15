# 4×20 캐릭터 LCD (HD44780/CS0066) 통합 설계

**작성일**: 2026-05-15
**대상 장치**: ABC020004B02-YIY-R-01 (Gemini, CS0066 컨트롤러, HD44780 호환)
**호스트**: STM32 Nucleo G474RE (PlatformIO, STM32Cube)

## 배경 및 목표

기존 프로젝트는 SPI ILI9488(480×320 컬러 TFT)을 위한 `lcd_dashboard` 모듈을 가지고 있으나 비활성 상태(`LCD_DASHBOARD_ENABLED=false`)이다. 신규 4×20 캐릭터 LCD로 **완전히 교체**하여 PWM/CAN 운용 상태와 채널 설정·측정값을 항상 표시한다.

### 결정된 요구사항

- **표시 내용**: 운용 상태 중심 고정 표시 (PWM/CAN 상태, CH1/CH2 설정 주파수·듀티, 측정 주파수)
- **인터페이스**: HD44780 4-bit 병렬 (R/W=GND 쓰기 전용)
- **레벨 시프트**: TXS0108E (3.3V ↔ 5V)
- **백라이트**: 5V 직렬저항 상시 ON
- **기존 ILI9488 코드**: 완전 제거

---

## 1. 전체 아키텍처

```
┌─────────────────────┐
│  STM32 Nucleo G474  │  3.3V
│                     │
│  GPIOB (RS/E/D4-D7) ├──┐
│  GPIOB (RW=GND)     │  │
└─────────────────────┘  │
                         ▼
                  ┌──────────────┐
                  │  TXS0108E    │  3.3V ⇄ 5V
                  │  레벨시프터   │  자동 방향, OE=HIGH
                  └──────┬───────┘
                         ▼ 5V
                  ┌──────────────┐
                  │ ABC020004B02 │  4×20 캐릭터 LCD
                  │  (CS0066)    │  HD44780 호환
                  │              │  Backlight: 5V + 직렬저항 상시 ON
                  └──────────────┘
```

### 핵심 결정 사항

| 항목 | 결정 | 이유 |
|---|---|---|
| 데이터 폭 | 4-bit 병렬 | GPIO 7개 → 6개로 절약 |
| R/W | GND 고정 (쓰기 전용) | 핀 1개 절약, busy flag 폴링 대신 데이터시트 타이밍 지연 사용 |
| 레벨 시프터 | TXS0108E | 양방향 자동, 3.3V/5V 분리 전원 지원 |
| 백라이트 | 직렬저항 상시 ON | 운용 상태 표시용이므로 항상 켜짐 필요 |
| 기존 SPI 코드 | 완전 제거 | 같은 `lcd_dashboard` 네임스페이스로 충돌 |

---

## 2. 하드웨어 배선 + 핀맵

### LCD 16핀 매핑

| LCD 핀 | 신호 | 연결 | STM32 핀 (GPIO) | 비고 |
|---|---|---|---|---|
| 1 | VSS | GND | — | |
| 2 | VDD | +5V | — | 외부 5V 전원 |
| 3 | V0 | 콘트라스트 | — | 10kΩ 가변저항 (5V↔V0↔GND) |
| 4 | RS | TXS0108E A1 ⇄ B1 | **PB11** | 명령/데이터 선택 |
| 5 | R/W | GND 고정 | — | 쓰기 전용 |
| 6 | E | TXS0108E A2 ⇄ B2 | **PB12** | enable 펄스 |
| 7~10 | DB0~DB3 | NC (오픈) | — | 4-bit 모드 미사용 |
| 11 | DB4 | TXS0108E A3 ⇄ B3 | **PB13** | |
| 12 | DB5 | TXS0108E A4 ⇄ B4 | **PB14** | |
| 13 | DB6 | TXS0108E A5 ⇄ B5 | **PB15** | |
| 14 | DB7 | TXS0108E A6 ⇄ B6 | **PB2** | |
| 15 | LEDA | +5V → 직렬저항 → LEDA | — | 22~33Ω, ≤180mA |
| 16 | LEDK | GND | — | |

### TXS0108E 결선

- **VCCA** = 3.3V (STM32 측)
- **VCCB** = 5V (LCD 측)
- **OE** = 3.3V 풀업 또는 GPIO HIGH 고정 (10kΩ 풀다운으로 부팅 시 출력 차단)
- A1~A6 ↔ B1~B6 (위 표 6채널 사용, 나머지 2채널 NC)
- A/B 양측 100nF 디커플링

### 기존 핀 충돌 해소

- **PB0/PB1** (LCD_DC, LCD_RST) → 사용 중단, 제거
- **PA4/PA5/PA6/PA7** (SPI1) → 사용 중단, 제거
- **PA5 충돌 해결**: SPI1_SCK 사라지므로 STATUS_LED_PIN(PA5/LD2) 정상 사용 가능 → `STATUS_LED_ENABLED`의 `!LCD_DASHBOARD_ENABLED` 의존성 제거

### 영향 없는 기존 핀 (그대로 유지)

PA0/PA1(ADC), PB4/PB10(PWM), PA10/PB5(측정), PA11/PA12(CAN), PA2/PA3(LPUART)

---

## 3. 펌웨어 모듈 구조

### 모듈 분리

```
include/
├── hd44780.h          신규: 재사용 가능한 HD44780 4-bit 드라이버
├── lcd_dashboard.h    수정: 시그니처 변경 (SPI 핸들 제거)
├── pins.h             수정: SPI/LCD_CS/DC/RST 제거, HD44780 핀 추가
└── system_config.h    수정: LCD_DASHBOARD_ENABLED=true, STATUS_LED 의존성 제거

src/
├── hd44780.cpp        신규: 비트뱅 4-bit 드라이버 + delayUs()
├── lcd_dashboard.cpp  재작성: ILI9488 코드 제거, hd44780 호출
└── main.cpp           수정: SPI1 init/MspInit 제거, lcd_dashboard::init() 시그니처 변경
```

### `hd44780.h` (저수준 드라이버)

```cpp
#pragma once
#include <stdint.h>

namespace hd44780 {

bool init();                                    // 4-bit 초기화 (HD44780 spec)
void clear();                                   // 0x01 + 1.52ms 대기
void home();                                    // 0x02 + 1.52ms 대기
void setCursor(uint8_t col, uint8_t row);       // row 0~3, col 0~19
void writeChar(char c);                         // RS=1, 4-bit 2회 + 37us
void writeString(const char *s);
void writePadded(const char *s, uint8_t width); // 고정폭 출력 (잔여 칸 공백)

}  // namespace hd44780
```

### 구현 핵심 포인트

- **`delayUs(uint32_t us)`**: HAL_Delay은 1ms 단위라 부족. **DWT CYCCNT** 기반 busy-wait 권장 (또는 `__NOP` 루프 캘리브레이션)
- HD44780 명령 후 대기시간:
  - 일반 명령/데이터: **37µs**
  - clear/home: **1.52ms**
  - E 펄스 폭: **≥230ns** HIGH
- `writeNibble()` 시퀀스: 4비트 GPIO 세팅 → E HIGH (≥230ns) → E LOW → 37µs 대기
- 초기화 시퀀스 (HD44780 4-bit 모드 진입):
  1. power-on 후 **40ms** 대기
  2. function set 0x33 (8-bit 보장) → 4.1ms
  3. function set 0x32 (4-bit 진입) → 100µs
  4. function set 0x28 (4-bit, 2-line, 5×8) → 37µs
  5. display control 0x0C (display on, cursor off) → 37µs
  6. entry mode 0x06 (auto-increment) → 37µs
  7. clear 0x01 → 1.52ms

### `lcd_dashboard.h` (변경)

```cpp
#pragma once
#include "dashboard.h"

namespace lcd_dashboard {

bool init();                                // SPI 핸들 인자 제거
bool isReady();
void render(const DashboardState &state);

}
```

### `pins.h` 변경

```cpp
// 제거: LCD_SPI_*, LCD_CS_PIN, LCD_DC_PIN, LCD_RST_PIN

// 추가:
static const GpioPin LCD_RS_PIN{GPIOB, GPIO_PIN_11, "PB11/LCD_RS"};
static const GpioPin LCD_E_PIN {GPIOB, GPIO_PIN_12, "PB12/LCD_E"};
static const GpioPin LCD_D4_PIN{GPIOB, GPIO_PIN_13, "PB13/LCD_D4"};
static const GpioPin LCD_D5_PIN{GPIOB, GPIO_PIN_14, "PB14/LCD_D5"};
static const GpioPin LCD_D6_PIN{GPIOB, GPIO_PIN_15, "PB15/LCD_D6"};
static const GpioPin LCD_D7_PIN{GPIOB, GPIO_PIN_2,  "PB2/LCD_D7"};
```

### `system_config.h` 변경

```cpp
constexpr bool LCD_DASHBOARD_ENABLED = true;            // false → true
constexpr unsigned long LCD_DASHBOARD_INTERVAL_MS = 200;
constexpr bool STATUS_LED_ENABLED = true;               // !LCD_DASHBOARD_ENABLED 의존 제거
```

---

## 4. 4×20 화면 레이아웃

### 최종 레이아웃 (열 0~19)

```
        Col: 0         1
             01234567890123456789
        R0:  PWM:ON  CAN:OK     |     ← 상태 + 우측 끝 하트비트(↻ 회전)
        R1:  CH1: 1500Hz  50.0%       ← 설정 주파수/듀티 (C4~10 freq, C12~17 duty)
        R2:  CH2:  900Hz  25.0%
        R3:  M1: 1499 M2:  899        ← 측정 주파수 (C3~7 m1, C12~16 m2)
```

### 칸별 사양

| 영역 | 위치 | 폭 | 포맷 | 소스 (`DashboardState`/`DashboardChannel`) |
|---|---|---|---|---|
| `PWM:` 라벨 | R0 C0~3 | 4 | 고정 | — |
| PWM 상태 | R0 C4~6 | 3 | `ON ` / `OFF` | `state.pwmEnabled` |
| 공백 | R0 C7 | 1 | ` ` | — |
| `CAN:` 라벨 | R0 C8~11 | 4 | 고정 | — |
| CAN 상태 | R0 C12~13 | 2 | `OK` / `WD` / `--` | `state.canWatchdogTriggered`, `state.hasReceivedCommand` |
| 공백 | R0 C14~18 | 5 | ` ` | — |
| 하트비트 | R0 C19 | 1 | `|/-\` 회전 | render마다 카운터 증가 |
| CH 라벨 | R1/R2 C0~3 | 4 | `CH1:` / `CH2:` | — |
| 설정 주파수 | R1/R2 C4~10 | 7 | `%5dHz` (우측정렬) | `chN.commandedFrequencyHz` (반올림 → int) |
| 공백 | R1/R2 C11 | 1 | ` ` | — |
| 설정 듀티 | R1/R2 C12~17 | 6 | `%5.1f%%` | `chN.commandedDutyPercent` |
| 공백 | R1/R2 C18~19 | 2 | ` ` | — |
| MEAS 라벨 | R3 C0~2, C9~11 | 3 | `M1:` / `M2:` | — |
| 측정 주파수 | R3 C3~7, C12~16 | 5 | `%5d` | `chN.measurement` 에서 파생: `periodUs>0 && valid` 시 `1000000 / periodUs`, 아니면 `--` |
| 공백 | R3 C8, C17~19 | 1+3 | ` ` | — |

### 표시 규칙

- **모든 숫자 우측 정렬, 빈 칸은 공백** — 자릿수 변동 시 잔존 글자 방지
- **clear() 호출 안 함** — 깜빡임 방지. `setCursor()` 후 고정폭 문자열로 덮어씀
- **하트비트 회전**: `|` → `/` → `-` → `\` → 반복. render 호출마다(200ms) 다음 문자
  - **드라이버가 살아 있다는 가시 신호** (R/W=GND라 init 무응답 검증 불가)
- **고장 상황 표시**:
  - PWM disabled → `OFF`
  - CAN watchdog 트리거 또는 `hasReceivedCommand=false` 시 → `WD`
  - 측정 미수신 (`measurement.valid=false` 또는 `periodUs==0`) → `   --` (3칸 공백+`--`)
  - 99999 Hz 초과 → 99999로 clamp

### 측정 주파수 계산

`PulseMeasurement` 구조체에는 `frequencyHz` 필드가 없음. 주파수는 `periodUs`로부터 파생:

```cpp
int frequencyHz(const PulseMeasurement &m) {
  if (!m.valid || m.periodUs == 0) return -1;     // 매직값 (또는 별도 valid 플래그)
  uint32_t hz = 1000000UL / m.periodUs;
  return (hz > 99999) ? 99999 : static_cast<int>(hz);
}
```

### 정적 라벨은 init 직후 1회만 출력

`PWM:`, `CAN:`, `CH1:`, `CH2:`, `M1:`, `M2:` 라벨은 `lcd_dashboard::init()` 끝에서 한 번만 그림. 이후 `render()`는 변경되는 칸만 덮어씀.

---

## 5. 렌더링 전략 + 부분 갱신

### 핵심 결정

기존 `dashboardChangedMeaningfully()` 게이트는 LCD 렌더링에 사용하지 않음. raw ADC 변동에 너무 민감해서 사실상 매번 통과 → 캐릭터 LCD에는 과도. **시간 게이트 + 행 단위 diff**로 대체.

### 렌더 흐름 (의사 코드)

```cpp
namespace lcd_dashboard {

namespace {
  char g_prevRow[4][21] = {{0}};      // 마지막 출력 캐시 (20자 + null)
  uint32_t g_lastRenderMs = 0;
  uint8_t g_heartbeatIdx = 0;
  constexpr char HEARTBEAT[] = "|/-\\";
}

void render(const DashboardState &state) {
  if (!g_ready) return;

  const uint32_t now = HAL_GetTick();
  if (now - g_lastRenderMs < LCD_DASHBOARD_INTERVAL_MS) return;
  g_lastRenderMs = now;

  char row[4][21];
  formatStatusRow(row[0], state, HEARTBEAT[g_heartbeatIdx]);   // R0
  formatChannelRow(row[1], 1, state.ch1);                      // R1
  formatChannelRow(row[2], 2, state.ch2);                      // R2
  formatMeasureRow(row[3], state);                             // R3
  g_heartbeatIdx = (g_heartbeatIdx + 1) & 0x03;

  for (int r = 0; r < 4; r++) {
    if (memcmp(row[r], g_prevRow[r], 20) != 0) {
      hd44780::setCursor(0, r);
      hd44780::writeString(row[r]);
      memcpy(g_prevRow[r], row[r], 21);
    }
  }
}

}
```

### 비용 분석

| 항목 | 시간 |
|---|---|
| 1글자 쓰기 (4-bit × 2 + 37µs) | ≈ 50µs |
| 1행(20자) 풀 쓰기 | ≈ 1ms |
| 4행 풀 쓰기 (최악) | ≈ 4ms |
| 200ms 주기 CPU 점유율 | ≈ **2%** |

### 행별 갱신 패턴

- **R0 (상태+하트비트)**: 매 200ms마다 항상 갱신 → 화면이 살아 있다는 가시 신호
- **R1/R2 (CH 설정)**: ADC 노이즈로 듀티값이 0.1% 단위로 흔들리면 매번 갱신될 수 있음 → 그래도 행 단위 1ms라 무시 가능. 추후 듀티 0.5% 양자화 추가 가능
- **R3 (측정)**: 측정 주파수가 ±1Hz 흔들리면 매번 갱신. 동일하게 무시 가능

### 에러/엣지 핸들링

| 상황 | 처리 |
|---|---|
| `init()` 호출 전 `render()` | `g_ready=false` → 즉시 return |
| HD44780 초기화 실제 실패 | **검출 불가** (R/W=GND). 화면 빈 상태 유지 → 하트비트 안 보임이 사용자 신호 |
| 측정 미수신 (`measurement.valid=false`) | `formatMeasureRow`에서 `   --`로 표시 |
| 비정상 큰 freq (>99999) | `%5d` 포맷 오버플로 → 사전 clamp |

### 라이프사이클

```cpp
// main.cpp setup() 내
if (LCD_DASHBOARD_ENABLED) {
  lcd_dashboard::init();
}

// main.cpp loop() 내 (기존 위치 유지)
if (LCD_DASHBOARD_ENABLED) {
  lcd_dashboard::render(buildDashboardState(...));
}
```

---

## 6. 기존 코드 정리 + 테스트 계획

### 제거 대상 (기존 ILI9488 / SPI 코드)

| 위치 | 항목 |
|---|---|
| `main.cpp` | `static SPI_HandleTypeDef hspi1;` |
| `main.cpp` | `MX_SPI1_Init()` 함수 + `setup()` 호출 |
| `main.cpp` | `HAL_SPI_MspInit(SPI_HandleTypeDef*)` SPI1 케이스 / GPIO Alt 설정 |
| `main.cpp` | `LCD_CS_PIN`, `LCD_DC_PIN`, `LCD_RST_PIN` GPIO init |
| `main.cpp` | `lcd_dashboard::init(hspi1)` 호출 → `lcd_dashboard::init()` |
| `pins.h` | `LCD_SPI_SCK_PIN`, `LCD_SPI_MISO_PIN`, `LCD_SPI_MOSI_PIN` |
| `pins.h` | `LCD_CS_PIN`, `LCD_DC_PIN`, `LCD_RST_PIN` |
| `lcd_dashboard.cpp` | 파일 전체 재작성 |
| `system_config.h` | `LCD_DASHBOARD_ENABLED = false` → `true` |
| `system_config.h` | `STATUS_LED_ENABLED = !LCD_DASHBOARD_ENABLED` → `true` |

### 신규 추가

| 위치 | 항목 |
|---|---|
| `pins.h` | `LCD_RS_PIN`, `LCD_E_PIN`, `LCD_D4_PIN`~`LCD_D7_PIN` (PB11/PB12/PB13/PB14/PB15/PB2) |
| `main.cpp` `MX_GPIO_Init()` | 6개 LCD GPIO 출력 모드 init |
| `include/hd44780.h` | 신규 헤더 |
| `src/hd44780.cpp` | 신규 4-bit 비트뱅 드라이버 + `delayUs()` 유틸 |

### 테스트 계획

#### 1) 하드웨어 검증 (전원 인가 직후, 펌웨어 무관)

- [ ] LCD VDD = 5.0±0.2V (멀티미터)
- [ ] TXS0108E VCCA=3.3V, VCCB=5V 측정
- [ ] OE 핀 HIGH 확인 (3.3V)
- [ ] 백라이트 점등 + 직렬저항 양단 전압 측정 → I = V/R로 LED 전류 ≤ 180mA 확인
- [ ] V0 가변저항 돌려서 콘트라스트 변화 시 검은 사각형 행 확인

#### 2) 펌웨어 부트 검증

- [ ] 부트 후 1초 이내 정적 라벨(`PWM:`, `CAN:`, `CH1:`, `CH2:`, `M1:`, `M2:`) 표시
- [ ] R0 우측 끝 하트비트 회전 (`|` → `/` → `-` → `\`)
- [ ] 하트비트 안 돌면 → 초기화 시퀀스/타이밍 문제, V0 콘트라스트, 또는 배선 점검

#### 3) 동작 검증

- [ ] PWM 활성화 시 R0 `PWM:ON `, 비활성 시 `PWM:OFF`
- [ ] CAN 정상 수신 시 R0 `CAN:OK`, 워치독 트리거 시 `CAN:WD`, 미수신 시 `CAN:--`
- [ ] POT1 돌렸을 때 R1의 듀티값이 0~100% 범위에서 변화
- [ ] POT2 돌렸을 때 R2의 듀티값 변화
- [ ] PWM 측정 핀(PA10/PB5)으로 신호 입력 시 R3 측정 주파수가 R1/R2 설정값과 ±1Hz 일치

#### 4) 안정성 검증

- [ ] 30분 연속 동작 후 화면 깨짐(잔존 글자, 깨진 셀) 없음
- [ ] CAN 메시지 폭주 시 LCD 갱신 지연 없음 (200ms 간격 유지)
- [ ] PWM 변경 직후 R1/R2 200ms 이내 반영
- [ ] 시리얼 CSV 로그(`ADC_DATA_LOG_ENABLED`)와 LCD 동시 동작 시 둘 다 정상

#### 5) 회귀 검증

- [ ] FDCAN1 송수신 정상 (TX/RX 카운터)
- [ ] PWM 출력 파형 정상 (오실로스코프)
- [ ] LPUART1 시리얼 로그 정상

---

## 부록: LCD 데이터시트 핵심

- 모델: ABC020004B02-YIY-R-01 (Gemini)
- 컨트롤러: CS0066 (HD44780 호환)
- 디스플레이: 20문자 × 4행 (5×8 도트 폰트)
- 16핀 표준 핀아웃
- 백라이트: Yellow-Green LED, 5V 180mA (직렬저항 별도 필요)
- VDD: 4.5~5.5V
- 동작 온도: −20 ~ +70°C
