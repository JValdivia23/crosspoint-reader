#pragma once

#include "activities/Activity.h"
#include "util/SwitchBotHistory.h"
#include "util/SwitchBotSensor.h"

class ThermometerActivity final : public Activity {
  SwitchBotReading displayedReading{};
  switchbot_history::SyncStatus displayedSync{};
  int displayedSensorIdx = 0;
  int displayedSensorCount = 0;
  uint32_t lastPollMs = 0;
  uint32_t lastRenderMs = 0;
  uint32_t lastInteractionMs = 0;
  uint32_t lastSyncAttemptMs = 0;
  uint32_t lastSyncRenderMs = 0;
  uint8_t fastRefreshCount = 0;
  bool forceFullCleanRefresh = true;
  bool scanStarted = false;
  bool syncTriggeredForSession = false;
  bool wasUsbConnected = false;
  char loadedChartMac[18] = "";

 public:
  explicit ThermometerActivity(GfxRenderer& renderer, MappedInputManager& mappedInput)
      : Activity("Thermometer", renderer, mappedInput) {}

  void onEnter() override;
  void onExit() override;
  void loop() override;
  void render(RenderLock&&) override;
  bool preventAutoSleep() override { return true; }
};
