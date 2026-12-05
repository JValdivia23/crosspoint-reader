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

  displayedPrimary = SwitchBotReading{};
  displayedSecondary = SwitchBotReading{};
  displayedSync = switchbot_history::SyncStatus{};
  displayedSensorCount = 0;
  lastPollMs = 0;
  lastRenderMs = 0;
  lastInteractionMs = millis();
  lastSyncAttemptMs0 = 0;
  lastSyncAttemptMs1 = 0;
  lastSyncRenderMs = 0;
  fastRefreshCount = 0;
  forceFullCleanRefresh = true;
  syncTriggeredForSession0 = false;
  syncTriggeredForSession1 = false;
  wasUsbConnected = gpio.isUsbConnected();
  loadedChartMac0[0] = '\0';
  loadedChartMac1[0] = '\0';
  switchbot_history::resetStatus();

  // Seed with any last known readings from RTC memory so the screen isn't blank while scanning.
  const auto& rtc = switchbot::getRtcState();
  if (rtc.lastReading.valid) {
    switchbot::seedCachedReading(rtc.lastReading);
  }
  if (rtc.lastReading2.valid) {
    switchbot::seedCachedReading(rtc.lastReading2);
  }

  // Pre-load 12h temperature charts from SD CSV for both known sensor MACs in a single pass.
  const char* initMac0 = SETTINGS.thermometerMac[0] ? SETTINGS.thermometerMac
                                                    : (rtc.lastReading.valid ? rtc.lastReading.mac : nullptr);
  const char* initMac1 = SETTINGS.thermometerMac2[0] ? SETTINGS.thermometerMac2
                                                     : (rtc.lastReading2.valid ? rtc.lastReading2.mac : nullptr);
  if ((initMac0 && initMac0[0] != '\0') || (initMac1 && initMac1[0] != '\0')) {
    const int64_t nowEp = static_cast<int64_t>(time(nullptr));
    switchbot_history::loadRecentHistory12hPair(initMac0, initMac1, nowEp);
    if (initMac0 && initMac0[0] != '\0') {
      std::strncpy(loadedChartMac0, initMac0, sizeof(loadedChartMac0) - 1);
      loadedChartMac0[sizeof(loadedChartMac0) - 1] = '\0';
    }
    if (initMac1 && initMac1[0] != '\0') {
      std::strncpy(loadedChartMac1, initMac1, sizeof(loadedChartMac1) - 1);
      loadedChartMac1[sizeof(loadedChartMac1) - 1] = '\0';
    }
  }

  scanStarted = switchbot::startLiveScan(SETTINGS.thermometerMac[0] ? SETTINGS.thermometerMac : nullptr,
                                         SETTINGS.thermometerMac2[0] ? SETTINGS.thermometerMac2 : nullptr);
  if (!scanStarted) {
    LOG_ERR("THM", "Failed to start SwitchBot BLE scan");
  }

  switchbot::getSensorPair(displayedPrimary, displayedSecondary, &displayedSensorCount);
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
    // While charging, Left re-triggers an immediate onboard history sync for both sensors.
    // On battery with 2 sensors, Left swaps IN <-> OUT cleanly.
    if (gpio.isUsbConnected() && !switchbot_history::isSyncing()) {
      syncTriggeredForSession0 = false;
      syncTriggeredForSession1 = false;
      if (displayedPrimary.valid) {
        const int8_t bat = displayedPrimary.hasBattery ? static_cast<int8_t>(displayedPrimary.battery) : -1;
        if (switchbot_history::startSync(displayedPrimary.mac, displayedPrimary.addrType, bat, displayedPrimary.rssi)) {
          lastSyncAttemptMs0 = millis();
          syncTriggeredForSession0 = true;
        }
      } else if (displayedSecondary.valid) {
        const int8_t bat = displayedSecondary.hasBattery ? static_cast<int8_t>(displayedSecondary.battery) : -1;
        if (switchbot_history::startSync(displayedSecondary.mac, displayedSecondary.addrType, bat,
                                         displayedSecondary.rssi)) {
          lastSyncAttemptMs1 = millis();
          syncTriggeredForSession1 = true;
        }
      }
    } else if (!gpio.isUsbConnected()) {
      char newMac0[18] = "";
      char newMac1[18] = "";
      if (switchbot::swapSensorPair(newMac0, sizeof(newMac0), newMac1, sizeof(newMac1))) {
        std::strncpy(SETTINGS.thermometerMac, newMac0, sizeof(SETTINGS.thermometerMac) - 1);
        SETTINGS.thermometerMac[sizeof(SETTINGS.thermometerMac) - 1] = '\0';
        std::strncpy(SETTINGS.thermometerMac2, newMac1, sizeof(SETTINGS.thermometerMac2) - 1);
        SETTINGS.thermometerMac2[sizeof(SETTINGS.thermometerMac2) - 1] = '\0';
        SETTINGS.saveToFile();
        switchbot::swapTempHistory12h();
        std::strncpy(loadedChartMac0, newMac0, sizeof(loadedChartMac0) - 1);
        loadedChartMac0[sizeof(loadedChartMac0) - 1] = '\0';
        std::strncpy(loadedChartMac1, newMac1, sizeof(loadedChartMac1) - 1);
        loadedChartMac1[sizeof(loadedChartMac1) - 1] = '\0';
        switchbot::getSensorPair(displayedPrimary, displayedSecondary, &displayedSensorCount);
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
    char newMac0[18] = "";
    char newMac1[18] = "";
    if (switchbot::swapSensorPair(newMac0, sizeof(newMac0), newMac1, sizeof(newMac1))) {
      switchbot_history::cancelSync(/*waitForStop=*/true);
      switchbot_history::resetStatus();
      syncTriggeredForSession0 = false;
      syncTriggeredForSession1 = false;
      std::strncpy(SETTINGS.thermometerMac, newMac0, sizeof(SETTINGS.thermometerMac) - 1);
      SETTINGS.thermometerMac[sizeof(SETTINGS.thermometerMac) - 1] = '\0';
      std::strncpy(SETTINGS.thermometerMac2, newMac1, sizeof(SETTINGS.thermometerMac2) - 1);
      SETTINGS.thermometerMac2[sizeof(SETTINGS.thermometerMac2) - 1] = '\0';
      SETTINGS.saveToFile();
      // Swap RTC 12h chart buffers in place so we never lose in-RAM battery history.
      switchbot::swapTempHistory12h();
      std::strncpy(loadedChartMac0, newMac0, sizeof(loadedChartMac0) - 1);
      loadedChartMac0[sizeof(loadedChartMac0) - 1] = '\0';
      std::strncpy(loadedChartMac1, newMac1, sizeof(loadedChartMac1) - 1);
      loadedChartMac1[sizeof(loadedChartMac1) - 1] = '\0';
      switchbot::getSensorPair(displayedPrimary, displayedSecondary, &displayedSensorCount);
      forceFullCleanRefresh = true;
      requestUpdate();
    }
    return;
  }

  const uint32_t now = millis();
  const bool usbConnected = gpio.isUsbConnected();
  if (usbConnected && !wasUsbConnected) {
    // Just plugged in USB: allow an immediate history sync for both sensors and reset inactivity timer.
    syncTriggeredForSession0 = false;
    syncTriggeredForSession1 = false;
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

  SwitchBotReading curPrimary{};
  SwitchBotReading curSecondary{};
  int count = 0;
  switchbot::getSensorPair(curPrimary, curSecondary, &count);

  // Auto-lock discovered MACs in settings once so a newly-powered sensor never hijacks Slot 0.
  bool settingsDirty = false;
  if (SETTINGS.thermometerMac[0] == '\0' && curPrimary.valid && curPrimary.mac[0] != '\0') {
    std::strncpy(SETTINGS.thermometerMac, curPrimary.mac, sizeof(SETTINGS.thermometerMac) - 1);
    SETTINGS.thermometerMac[sizeof(SETTINGS.thermometerMac) - 1] = '\0';
    settingsDirty = true;
  }
  if (SETTINGS.thermometerMac2[0] == '\0' && curSecondary.valid && curSecondary.mac[0] != '\0' &&
      std::strcmp(SETTINGS.thermometerMac, curSecondary.mac) != 0) {
    std::strncpy(SETTINGS.thermometerMac2, curSecondary.mac, sizeof(SETTINGS.thermometerMac2) - 1);
    SETTINGS.thermometerMac2[sizeof(SETTINGS.thermometerMac2) - 1] = '\0';
    settingsDirty = true;
  }
  if (settingsDirty) {
    switchbot::setPreferredMacs(SETTINGS.thermometerMac[0] ? SETTINGS.thermometerMac : nullptr,
                                SETTINGS.thermometerMac2[0] ? SETTINGS.thermometerMac2 : nullptr);
    SETTINGS.saveToFile();
  }

  const int64_t fallbackEp = static_cast<int64_t>(time(nullptr));
  bool needReload0 = curPrimary.valid && curPrimary.mac[0] != '\0' && std::strcmp(loadedChartMac0, curPrimary.mac) != 0;
  bool needReload1 =
      curSecondary.valid && curSecondary.mac[0] != '\0' && std::strcmp(loadedChartMac1, curSecondary.mac) != 0;
  if (needReload0 || needReload1) {
    if (needReload0) {
      switchbot::ensureTempHistorySlot(0, curPrimary.mac);
      std::strncpy(loadedChartMac0, curPrimary.mac, sizeof(loadedChartMac0) - 1);
      loadedChartMac0[sizeof(loadedChartMac0) - 1] = '\0';
    }
    if (needReload1) {
      switchbot::ensureTempHistorySlot(1, curSecondary.mac);
      std::strncpy(loadedChartMac1, curSecondary.mac, sizeof(loadedChartMac1) - 1);
      loadedChartMac1[sizeof(loadedChartMac1) - 1] = '\0';
    }
    switchbot_history::loadRecentHistory12hPair(needReload0 ? curPrimary.mac : nullptr,
                                                needReload1 ? curSecondary.mac : nullptr, fallbackEp);
  }

  if (curPrimary.valid && curPrimary.mac[0] != '\0') {
    const int64_t ep = curPrimary.updatedEpoch >= 1704067200 ? curPrimary.updatedEpoch : fallbackEp;
    switchbot::recordTempHistorySample(0, curPrimary.mac, ep, curPrimary.tempC);
  }
  if (curSecondary.valid && curSecondary.mac[0] != '\0') {
    const int64_t ep = curSecondary.updatedEpoch >= 1704067200 ? curSecondary.updatedEpoch : fallbackEp;
    switchbot::recordTempHistorySample(1, curSecondary.mac, ep, curSecondary.tempC);
  }

  // Auto-sync SwitchBot onboard history sequentially for BOTH sensors while charging on USB.
  constexpr uint32_t kResyncIntervalMs = 15UL * 60UL * 1000UL;
  if (usbConnected && !syncingNow) {
    if (curPrimary.valid && curPrimary.mac[0] != '\0' &&
        (!syncTriggeredForSession0 || (now - lastSyncAttemptMs0 >= kResyncIntervalMs))) {
      const int8_t bat = curPrimary.hasBattery ? static_cast<int8_t>(curPrimary.battery) : -1;
      if (switchbot_history::startSync(curPrimary.mac, curPrimary.addrType, bat, curPrimary.rssi)) {
        syncTriggeredForSession0 = true;
        lastSyncAttemptMs0 = now;
        lastInteractionMs = now;
      }
    } else if (curSecondary.valid && curSecondary.mac[0] != '\0' &&
               (!syncTriggeredForSession1 || (now - lastSyncAttemptMs1 >= kResyncIntervalMs))) {
      const int8_t bat = curSecondary.hasBattery ? static_cast<int8_t>(curSecondary.battery) : -1;
      if (switchbot_history::startSync(curSecondary.mac, curSecondary.addrType, bat, curSecondary.rssi)) {
        syncTriggeredForSession1 = true;
        lastSyncAttemptMs1 = now;
        lastInteractionMs = now;
      }
    }
  }

  const auto syncNow = switchbot_history::getSyncStatus();
  const bool syncPhaseChanged =
      (syncNow.phase != displayedSync.phase) || (std::strcmp(syncNow.mac, displayedSync.mac) != 0);
  // Immediately refresh the 12h chart from SD CSV as soon as an onboard history sync completes.
  if (syncPhaseChanged && syncNow.phase == switchbot_history::SyncPhase::Done) {
    switchbot_history::loadRecentHistory12hPair(curPrimary.valid ? curPrimary.mac : nullptr,
                                                curSecondary.valid ? curSecondary.mac : nullptr, fallbackEp);
    if (curPrimary.valid && curPrimary.mac[0] != '\0') {
      const int64_t ep = curPrimary.updatedEpoch >= 1704067200 ? curPrimary.updatedEpoch : fallbackEp;
      switchbot::recordTempHistorySample(0, curPrimary.mac, ep, curPrimary.tempC);
    }
    if (curSecondary.valid && curSecondary.mac[0] != '\0') {
      const int64_t ep = curSecondary.updatedEpoch >= 1704067200 ? curSecondary.updatedEpoch : fallbackEp;
      switchbot::recordTempHistorySample(1, curSecondary.mac, ep, curSecondary.tempC);
    }
  }
  const bool syncProgressTick =
      (syncNow.phase == switchbot_history::SyncPhase::Syncing) &&
      (syncNow.fetchedCount != displayedSync.fetchedCount) && (now - lastSyncRenderMs >= 2500);

  const bool firstValid =
      (!displayedPrimary.valid && curPrimary.valid) || (!displayedSecondary.valid && curSecondary.valid);
  const bool valueChanged = !curPrimary.roughlyEquals(displayedPrimary) || !curSecondary.roughlyEquals(displayedSecondary);
  const bool metaChanged = (count != displayedSensorCount);
  const bool periodicAgeTick = (curPrimary.valid || curSecondary.valid) && (now - lastRenderMs >= 30000);

  if (firstValid || valueChanged || metaChanged || periodicAgeTick || syncPhaseChanged || syncProgressTick) {
    displayedPrimary = curPrimary;
    displayedSecondary = curSecondary;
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
  const char* syncTag = "history";
  if (displayedSync.mac[0] != '\0') {
    if (displayedPrimary.valid && std::strcmp(displayedSync.mac, displayedPrimary.mac) == 0) {
      syncTag = "In";
    } else if (displayedSecondary.valid && std::strcmp(displayedSync.mac, displayedSecondary.mac) == 0) {
      syncTag = "Out";
    }
  }

  switch (displayedSync.phase) {
    case switchbot_history::SyncPhase::Connecting:
      std::snprintf(syncLineBuf, sizeof(syncLineBuf), "USB  •  Connecting %s for sync...", syncTag);
      break;
    case switchbot_history::SyncPhase::Syncing:
      if (displayedSync.totalCount > 0) {
        const unsigned pct =
            static_cast<unsigned>((static_cast<uint64_t>(displayedSync.fetchedCount) * 100ULL) /
                                  displayedSync.totalCount);
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Syncing %s  %lu/%lu (%u%%)", syncTag,
                      static_cast<unsigned long>(displayedSync.fetchedCount),
                      static_cast<unsigned long>(displayedSync.totalCount), pct);
      } else {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "Syncing %s history...", syncTag);
      }
      break;
    case switchbot_history::SyncPhase::UpToDate:
      if (usbConnected) {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "USB  •  %s history up to date", syncTag);
      }
      break;
    case switchbot_history::SyncPhase::Done:
      if (usbConnected) {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "USB  •  %s %s", syncTag, displayedSync.detail);
      }
      break;
    case switchbot_history::SyncPhase::Error:
      if (usbConnected) {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "%s sync: %s", syncTag, displayedSync.detail);
      }
      break;
    case switchbot_history::SyncPhase::Idle:
    default:
      // Keep bottom box ultra-minimalistic on battery; only show status when USB is connected.
      if (usbConnected) {
        std::snprintf(syncLineBuf, sizeof(syncLineBuf), "USB  •  Waiting to sync history");
      }
      break;
  }

  ThermometerViewConfig cfg{};
  cfg.useCelsius = SETTINGS.thermometerUseCelsius != 0;
  cfg.isScreensaver = false;
  cfg.isCachedPrimary = false;
  cfg.isCachedSecondary = false;
  cfg.refreshMinutes = SETTINGS.thermometerRefreshMinutes == 0 ? 2 : SETTINGS.thermometerRefreshMinutes;
  cfg.clockFormat = SETTINGS.clockFormat;
  cfg.deviceBatteryPct = static_cast<int>(powerManager.getBatteryPercentage());
  cfg.sensorCount = displayedSensorCount;
  cfg.nowMs = millis();
  cfg.syncLine = syncLineBuf[0] ? syncLineBuf : nullptr;
  cfg.historyPrimary = &switchbot::getTempHistory12h(0);
  cfg.historySecondary = &switchbot::getTempHistory12h(1);

  thermometer_ui::renderDashboard(renderer, displayedPrimary, displayedSecondary, cfg);

  const char* unitToggleLabel = cfg.useCelsius ? "°F" : "°C";
  const char* leftLabel = usbConnected ? "Sync" : (displayedSensorCount >= 2 ? "Swap" : "Refresh");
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
