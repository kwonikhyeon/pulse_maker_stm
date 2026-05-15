#pragma once

#include "dashboard.h"
#include "stm32g4xx_hal.h"

namespace lcd_dashboard {

bool init();
bool init(SPI_HandleTypeDef &);
bool isReady();
void render(const DashboardState &state);

}  // namespace lcd_dashboard
