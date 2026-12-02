#pragma once

#include "activities/Activity.h"
#include "util/SwitchBotSensor.h"

class ThermometerActivity final : public Activity {
  SwitchBotReading displayedReading{};
  int displayedSensorIdx = 0;
  int displayedSensorCount = 0;
  uint32_t lastPollMs = 0;
  uint32_t lastRenderMs = 0;
  uint32_t lastInteractionMs = 0;
  uint32_t lastLoggedMs = 0;
  uint8_t fastRefreshCount = 0;
  bool forceFullCleanRefresh = true;
  bool scanStarted = false;

 public:
  explicit ThermometerActivity(GfxRenderer& renderer, MappedInputManager& mappedInput)
      : Activity("Thermometer", renderer, mappedInput) {}

  void onEnter() override;
  void onExit() override;
  void loop() override;
  void render(RenderLock&&) override;
  bool preventAutoSleep() override { return true; }
};
