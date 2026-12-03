#pragma once

#include <cstdint>

#include "SwitchBotSensor.h"

class GfxRenderer;

struct ThermometerViewConfig {
  bool useCelsius = false;        // false = degF (default), true = degC
  bool isScreensaver = false;     // true = sleep screensaver chrome, false = live app chrome
  bool isCachedPrimary = false;   // true if primary fell back to cached RTC reading
  bool isCachedSecondary = false; // true if secondary fell back to cached RTC reading
  uint8_t refreshMinutes = 2;     // screensaver refresh cadence in minutes
  uint8_t clockFormat = 0;        // 0 = 24h, 1 = 12h
  int deviceBatteryPct = -1;      // X4 Classic's own battery (-1 = hide)
  int sensorCount = 0;
  uint32_t nowMs = 0;                                    // millis() for live-mode age display
  const char* syncLine = nullptr;                        // optional compact USB history sync status
  const SwitchBotTempHistory12h* historyPrimary = nullptr;
  const SwitchBotTempHistory12h* historySecondary = nullptr;
};

namespace thermometer_ui {

// Draws the dual-sensor Thermometer dashboard into `renderer`'s framebuffer (does NOT call displayBuffer).
void renderDashboard(const GfxRenderer& renderer, const SwitchBotReading& primary, const SwitchBotReading& secondary,
                     const ThermometerViewConfig& cfg);

}  // namespace thermometer_ui
