#pragma once

#include "dashboard.h"
#include "stm32g4xx_hal.h"

namespace lcd_dashboard {

bool init(SPI_HandleTypeDef &spi);
bool isReady();
void render(const DashboardState &state);

}
