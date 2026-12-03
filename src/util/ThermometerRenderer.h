#pragma once

#include <cstdint>

#include "SwitchBotSensor.h"

class GfxRenderer;

struct ThermometerViewConfig {
  bool useCelsius = false;       // false = degF (default), true = degC
  bool isScreensaver = false;    // true = sleep screensaver chrome, false = live app chrome
  bool isCachedReading = false;  // true if wake missed BLE and fell back to previous reading
  uint8_t refreshMinutes = 2;    // screensaver refresh cadence in minutes
  uint8_t clockFormat = 0;       // 0 = 24h, 1 = 12h
  int deviceBatteryPct = -1;     // X4 Classic's own battery (-1 = hide)
  int sensorIndex = 0;
  int sensorCount = 0;
  uint32_t nowMs = 0;                                  // millis() for live-mode age display
  const char* syncLine = nullptr;                      // optional history sync status line in footer
  const SwitchBotTempHistory12h* history12h = nullptr; // optional 12h sparkline data
};

namespace thermometer_ui {

// Draws the full Thermometer dashboard into `renderer`'s framebuffer (does NOT call displayBuffer).
void renderDashboard(const GfxRenderer& renderer, const SwitchBotReading& reading, const ThermometerViewConfig& cfg);

}  // namespace thermometer_ui
