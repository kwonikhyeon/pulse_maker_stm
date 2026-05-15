#pragma once

#include "dashboard.h"

namespace lcd_dashboard {

bool init();
bool isReady();
void render(const DashboardState &state);

}  // namespace lcd_dashboard
