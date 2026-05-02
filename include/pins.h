#pragma once

#include "stm32g4xx_hal.h"

struct GpioPin {
  GPIO_TypeDef *port;
  uint16_t pin;
  const char *name;
};

static const GpioPin POT_1_PIN{GPIOA, GPIO_PIN_0, "PA0/A0"};
static const GpioPin POT_2_PIN{GPIOA, GPIO_PIN_1, "PA1/A1"};

static const GpioPin PWM_1_PIN{GPIOB, GPIO_PIN_4, "PB4/D5/TIM3_CH1"};
static const GpioPin PWM_2_PIN{GPIOB, GPIO_PIN_10, "PB10/D6/TIM2_CH3"};
static const GpioPin PWM_1_MEASURE_PIN{GPIOA, GPIO_PIN_10, "PA10/D2"};
static const GpioPin PWM_2_MEASURE_PIN{GPIOB, GPIO_PIN_5, "PB5/D4"};

static const GpioPin STATUS_LED_PIN{GPIOA, GPIO_PIN_5, "PA5/LD2"};

static const GpioPin LCD_SPI_SCK_PIN{GPIOA, GPIO_PIN_5, "PA5/D13/SPI1_SCK"};
static const GpioPin LCD_SPI_MISO_PIN{GPIOA, GPIO_PIN_6, "PA6/D12/SPI1_MISO"};
static const GpioPin LCD_SPI_MOSI_PIN{GPIOA, GPIO_PIN_7, "PA7/D11/SPI1_MOSI"};
static const GpioPin LCD_CS_PIN{GPIOA, GPIO_PIN_4, "PA4/D10/LCD_CS"};
static const GpioPin LCD_DC_PIN{GPIOB, GPIO_PIN_0, "PB0/LCD_DC"};
static const GpioPin LCD_RST_PIN{GPIOB, GPIO_PIN_1, "PB1/LCD_RST"};

static const GpioPin LPUART1_TX_PIN{GPIOA, GPIO_PIN_2, "PA2/LPUART1_TX"};
static const GpioPin LPUART1_RX_PIN{GPIOA, GPIO_PIN_3, "PA3/LPUART1_RX"};

static const GpioPin FDCAN1_RX_PIN{GPIOA, GPIO_PIN_11, "PA11/FDCAN1_RX"};
static const GpioPin FDCAN1_TX_PIN{GPIOA, GPIO_PIN_12, "PA12/FDCAN1_TX"};
