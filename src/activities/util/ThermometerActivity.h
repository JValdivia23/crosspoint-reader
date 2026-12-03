#pragma once

#include "activities/Activity.h"
#include "util/SwitchBotHistory.h"
#include "util/SwitchBotSensor.h"

class ThermometerActivity final : public Activity {
  SwitchBotReading displayedPrimary{};
  SwitchBotReading displayedSecondary{};
  switchbot_history::SyncStatus displayedSync{};
  int displayedSensorCount = 0;
  uint32_t lastPollMs = 0;
  uint32_t lastRenderMs = 0;
  uint32_t lastInteractionMs = 0;
  uint32_t lastSyncAttemptMs0 = 0;
  uint32_t lastSyncAttemptMs1 = 0;
  uint32_t lastSyncRenderMs = 0;
  uint8_t fastRefreshCount = 0;
  bool forceFullCleanRefresh = true;
  bool scanStarted = false;
  bool syncTriggeredForSession0 = false;
  bool syncTriggeredForSession1 = false;
  bool wasUsbConnected = false;
  char loadedChartMac0[18] = "";
  char loadedChartMac1[18] = "";

 public:
  explicit ThermometerActivity(GfxRenderer& renderer, MappedInputManager& mappedInput)
      : Activity("Thermometer", renderer, mappedInput) {}

  void onEnter() override;
  void onExit() override;
  void loop() override;
  void render(RenderLock&&) override;
  bool preventAutoSleep() override { return true; }
};
