#include "ThermometerActivity.h"

#include <GfxRenderer.h>
#include <HalDisplay.h>
#include <HalGPIO.h>
#include <HalPowerManager.h>
#include <I18n.h>
#include <Logging.h>

#include <cstdio>
#include <cstring>
#include <ctime>

#include "CrossPointSettings.h"
#include "MappedInputManager.h"
#include "components/UITheme.h"
#include "util/SwitchBotHistory.h"
#include "util/ThermometerRenderer.h"

extern void enterThermometerSleep();

void ThermometerActivity::onEnter() {
  Activity::onEnter();

  displayedReading = SwitchBotReading{};
  displayedSync = switchbot_history::SyncStatus{};
  displayedSensorIdx = 0;
  displayedSensorCount = 0;
  lastPollMs = 0;
  lastRenderMs = 0;
  lastInteractionMs = millis();
  lastSyncAttemptMs = 0;
  lastSyncRenderMs = 0;
  fastRefreshCount = 0;
  forceFullCleanRefresh = true;
  syncTriggeredForSession = false;
  wasUsbConnected = gpio.isUsbConnected();
  loadedChartMac[0] = '\0';
  switchbot_history::resetStatus();

  // Seed with any last known reading from RTC memory so the screen isn't blank while scanning.
  const auto& rtc = switchbot::getRtcState();
  if (rtc.lastReading.valid) {
    switchbot::seedCachedReading(rtc.lastReading);
  }

  // Pre-load 12h temperature chart from SD CSV if we already know the target sensor MAC.
  const char* initMac = SETTINGS.thermometerMac[0] ? SETTINGS.thermometerMac
                                                   : (rtc.lastReading.valid ? rtc.lastReading.mac : nullptr);
  if (initMac && initMac[0] != '\0') {
    const int64_t nowEp = static_cast<int64_t>(time(nullptr));
    switchbot_history::loadRecentHistory12h(initMac, nowEp);
    std::strncpy(loadedChartMac, initMac, sizeof(loadedChartMac) - 1);
    loadedChartMac[sizeof(loadedChartMac) - 1] = '\0';
  }

  scanStarted = switchbot::startLiveScan(SETTINGS.thermometerMac[0] ? SETTINGS.thermometerMac : nullptr);
  if (!scanStarted) {
    LOG_ERR("THM", "Failed to start SwitchBot BLE scan");
  }

  switchbot::getSelectedReading(displayedReading, &displayedSensorIdx, &displayedSensorCount);
  requestUpdate();
}

void ThermometerActivity::onExit() {
  Activity::onExit();
  switchbot_history::cancelSync(/*waitForStop=*/true);
  if (scanStarted) {
    switchbot::stopScan(/*deinitBle=*/true);
    scanStarted = false;
  }
}

void ThermometerActivity::loop() {
  if (mappedInput.wasReleased(MappedInputManager::Button::Back)) {
    onGoHome(HomeMenuItem::THERMOMETER);
    return;
  }

  if (mappedInput.wasReleased(MappedInputManager::Button::Confirm)) {
    lastInteractionMs = millis();
    SETTINGS.thermometerUseCelsius = SETTINGS.thermometerUseCelsius ? 0 : 1;
    SETTINGS.saveToFile();
    requestUpdate();
    return;
  }

  if (mappedInput.wasReleased(MappedInputManager::Button::Left)) {
    lastInteractionMs = millis();
    forceFullCleanRefresh = true;
    // While charging, Left also re-triggers an immediate onboard history sync.
    if (gpio.isUsbConnected() && displayedReading.valid && !switchbot_history::isSyncing()) {
      const int8_t bat = displayedReading.hasBattery ? static_cast<int8_t>(displayedReading.battery) : -1;
      if (switchbot_history::startSync(displayedReading.mac, displayedReading.addrType, bat, displayedReading.rssi)) {
        lastSyncAttemptMs = millis();
        syncTriggeredForSession = true;
      }
    }
    requestUpdate();
    return;
  }

  if (mappedInput.wasReleased(MappedInputManager::Button::Right)) {
    switchbot_history::cancelSync(/*waitForStop=*/true);
    switchbot::requestOneShotThermometerSleep(true);
    enterThermometerSleep();
    return;
  }

  if (mappedInput.wasReleased(MappedInputManager::Button::Up) ||
      mappedInput.wasReleased(MappedInputManager::Button::Down)) {
    lastInteractionMs = millis();
    const int delta = mappedInput.wasReleased(MappedInputManager::Button::Down) ? +1 : -1;
    char newMac[18] = "";
    if (switchbot::cycleSelectedDevice(delta, newMac, sizeof(newMac))) {
      switchbot_history::cancelSync(/*waitForStop=*/true);
      switchbot_history::resetStatus();
      syncTriggeredForSession = false;
      std::strncpy(SETTINGS.thermometerMac, newMac, sizeof(SETTINGS.thermometerMac) - 1);
      SETTINGS.thermometerMac[sizeof(SETTINGS.thermometerMac) - 1] = '\0';
      SETTINGS.saveToFile();
      switchbot::getSelectedReading(displayedReading, &displayedSensorIdx, &displayedSensorCount);
      forceFullCleanRefresh = true;
      requestUpdate();
    }
    return;
  }

  const uint32_t now = millis();
  const bool usbConnected = gpio.isUsbConnected();
  if (usbConnected && !wasUsbConnected) {
    // Just plugged in USB: allow an immediate history sync and reset inactivity timer.
    syncTriggeredForSession = false;
    lastInteractionMs = now;
  }
  wasUsbConnected = usbConnected;

  const bool syncingNow = switchbot_history::isSyncing();
  if (syncingNow) {
    // Never auto-sleep while actively downloading onboard history on USB power.
    lastInteractionMs = now;
  } else {
    // Automatically drop from Live mode into battery-saving timed screensaver sleep after 2 min of inactivity.
    constexpr uint32_t kLiveInactivitySleepMs = 2UL * 60UL * 1000UL;
    if (now - lastInteractionMs >= kLiveInactivitySleepMs) {
      LOG_INF("THM", "2 min inactivity in live mode -> entering thermometer screensaver sleep");
      switchbot::requestOneShotThermometerSleep(true);
      enterThermometerSleep();
      return;
    }
  }

  if (now - lastPollMs < 250) return;
  lastPollMs = now;

  SwitchBotReading current{};
  int idx = 0;
  int count = 0;
  switchbot::getSelectedReading(current, &idx, &count);

  if (current.valid && current.mac[0] != '\0') {
    const int64_t sampleEp =
        current.updatedEpoch >= 1704067200 ? current.updatedEpoch : static_cast<int64_t>(time(nullptr));
    if (std::strcmp(loadedChartMac, current.mac) != 0) {
      switchbot::resetTempHistory12h(current.mac);
      switchbot_history::loadRecentHistory12h(current.mac, sampleEp);
      std::strncpy(loadedChartMac, current.mac, sizeof(loadedChartMac) - 1);
      loadedChartMac[sizeof(loadedChartMac) - 1] = '\0';
    }
    switchbot::recordTempHistorySample(current.mac, sampleEp, current.tempC);
  }

  // Auto-sync SwitchBot onboard history whenever charging on USB and we have a live sensor MAC.
  constexpr uint32_t kResyncIntervalMs = 15UL * 60UL * 1000UL;
  if (usbConnected && current.valid && current.mac[0] != '\0' && !syncingNow) {
    if (!syncTriggeredForSession || (now - lastSyncAttemptMs >= kResyncIntervalMs)) {
      const int8_t bat = current.hasBattery ? static_cast<int8_t>(current.battery) : -1;
      if (switchbot_history::startSync(current.mac, current.addrType, bat, current.rssi)) {
        syncTriggeredForSession = true;
        lastSyncAttemptMs = now;
        lastInteractionMs = now;
      }
    }
  }

  const auto syncNow = switchbot_history::getSyncStatus();
  const bool syncPhaseChanged = (syncNow.phase != displayedSync.phase);
  // Immediately refresh the 12h chart from SD CSV as soon as an onboard history sync completes.
  if (syncPhaseChanged && syncNow.phase == switchbot_history::SyncPhase::Done && current.valid &&
      current.mac[0] != '\0') {
    const int64_t nowEp =
        current.updatedEpoch >= 1704067200 ? current.updatedEpoch : static_cast<int64_t>(time(nullptr));
    switchbot_history::loadRecentHistory12h(current.mac, nowEp);
    switchbot::recordTempHistorySample(current.mac, nowEp, current.tempC);
  }
  const bool syncProgressTick =
      (syncNow.phase == switchbot_history::SyncPhase::Syncing) &&
      (syncNow.fetchedCount != displayedSync.fetchedCount) && (now - lastSyncRenderMs >= 2500);

  const bool firstValid = !displayedReading.valid && current.valid;
  const bool valueChanged = !current.roughlyEquals(displayedReading);
  const bool metaChanged = (idx != displayedSensorIdx) || (count != displayedSensorCount);
  const bool periodicAgeTick = current.valid && (now - lastRenderMs >= 30000);

  if (firstValid || valueChanged || metaChanged || periodicAgeTick || syncPhaseChanged || syncProgressTick) {
    displayedReading = current;
    displayedSensorIdx = idx;
    displayedSensorCount = count;
    displayedSync = syncNow;
    if (syncPhaseChanged || syncProgressTick) {
      lastSyncRenderMs = now;
    }
    if (firstValid) {
      forceFullCleanRefresh = true;
    }
    requestUpdate();
  }
}

void ThermometerActivity::render(RenderLock&&) {
  renderer.setOrientation(GfxRenderer::Orientation::Portrait);

  char syncLineBuf[64] = "";
  const bool usbConnected = gpio.isUsbConnected();
  switch (displayedSync.phase) {
    case switchbot_history::SyncPhase::Connecting:
      std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Charging  •  Connecting for history sync...");
      break;
    case switchbot_history::SyncPhase::Syncing:
      if (displayedSync.totalCount > 0) {
        const unsigned pct =
            static_cast<unsigned>((static_cast<uint64_t>(displayedSync.fetchedCount) * 100ULL) /
                                  displayedSync.totalCount);
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Syncing history  %lu / %lu (%u%%)",
                      static_cast<unsigned long>(displayedSync.fetchedCount),
                      static_cast<unsigned long>(displayedSync.totalCount), pct);
      } else {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Syncing sensor history...");
      }
      break;
    case switchbot_history::SyncPhase::UpToDate:
      std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Charging  •  Sensor history up to date");
      break;
    case switchbot_history::SyncPhase::Done:
      std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Charging  •  %s", displayedSync.detail);
      break;
    case switchbot_history::SyncPhase::Error:
      std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Sync: %s", displayedSync.detail);
      break;
    case switchbot_history::SyncPhase::Idle:
    default:
      if (usbConnected) {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Charging  •  Waiting to sync history");
      } else if (displayedSync.detail[0] != '\0') {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "%s", displayedSync.detail);
      } else {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Plug USB to auto-sync 68d history");
      }
      break;
  }

  ThermometerViewConfig cfg{};
  cfg.useCelsius = SETTINGS.thermometerUseCelsius != 0;
  cfg.isScreensaver = false;
  cfg.isCachedReading = false;
  cfg.refreshMinutes = SETTINGS.thermometerRefreshMinutes < 10 ? 60 : SETTINGS.thermometerRefreshMinutes;
  cfg.clockFormat = SETTINGS.clockFormat;
  cfg.deviceBatteryPct = static_cast<int>(powerManager.getBatteryPercentage());
  cfg.sensorIndex = displayedSensorIdx;
  cfg.sensorCount = displayedSensorCount;
  cfg.nowMs = millis();
  cfg.syncLine = syncLineBuf;
  cfg.history12h = &switchbot::getTempHistory12h();

  thermometer_ui::renderDashboard(renderer, displayedReading, cfg);

  const char* unitToggleLabel = cfg.useCelsius ? "°F" : "°C";
  const char* leftLabel = usbConnected ? "Sync" : "Refresh";
  const auto labels = mappedInput.mapLabels(tr(STR_BACK), unitToggleLabel, leftLabel, tr(STR_THERMOMETER_SLEEP_NOW));
  GUI.drawButtonHints(renderer, labels.btn1, labels.btn2, labels.btn3, labels.btn4);

  HalDisplay::RefreshMode mode = HalDisplay::FAST_REFRESH;
  if (forceFullCleanRefresh || fastRefreshCount >= 12) {
    mode = HalDisplay::HALF_REFRESH;
    forceFullCleanRefresh = false;
    fastRefreshCount = 0;
  } else {
    ++fastRefreshCount;
  }

  renderer.displayBuffer(mode);
  lastRenderMs = millis();
}
