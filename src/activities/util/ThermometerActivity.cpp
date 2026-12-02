#include "ThermometerActivity.h"

#include <GfxRenderer.h>
#include <HalDisplay.h>
#include <HalPowerManager.h>
#include <I18n.h>
#include <Logging.h>

#include <cstring>

#include "CrossPointSettings.h"
#include "MappedInputManager.h"
#include "components/UITheme.h"
#include "util/SwitchBotHistory.h"
#include "util/ThermometerRenderer.h"

extern void enterThermometerSleep();

void ThermometerActivity::onEnter() {
  Activity::onEnter();

  displayedReading = SwitchBotReading{};
  displayedSensorIdx = 0;
  displayedSensorCount = 0;
  lastPollMs = 0;
  lastRenderMs = 0;
  lastInteractionMs = millis();
  lastLoggedMs = 0;
  fastRefreshCount = 0;
  forceFullCleanRefresh = true;

  // Seed with any last known reading from RTC memory so the screen isn't blank while scanning.
  const auto& rtc = switchbot::getRtcState();
  if (rtc.lastReading.valid) {
    switchbot::seedCachedReading(rtc.lastReading);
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
  if (scanStarted) {
    switchbot::stopScan(/*deinitBle=*/true);
    scanStarted = false;
  }
  switchbot_history::flushToSd();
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
    requestUpdate();
    return;
  }

  if (mappedInput.wasReleased(MappedInputManager::Button::Right)) {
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
  // Automatically drop from Live mode into battery-saving timed screensaver sleep after 2 min of inactivity.
  constexpr uint32_t kLiveInactivitySleepMs = 2UL * 60UL * 1000UL;
  if (now - lastInteractionMs >= kLiveInactivitySleepMs) {
    LOG_INF("THM", "2 min inactivity in live mode -> entering thermometer screensaver sleep");
    switchbot::requestOneShotThermometerSleep(true);
    enterThermometerSleep();
    return;
  }

  if (now - lastPollMs < 250) return;
  lastPollMs = now;

  SwitchBotReading current{};
  int idx = 0;
  int count = 0;
  switchbot::getSelectedReading(current, &idx, &count);

  const bool firstValid = !displayedReading.valid && current.valid;
  const bool valueChanged = !current.roughlyEquals(displayedReading);
  const bool metaChanged = (idx != displayedSensorIdx) || (count != displayedSensorCount);
  const bool periodicAgeTick = current.valid && (now - lastRenderMs >= 30000);

  if (current.valid && (lastLoggedMs == 0 || now - lastLoggedMs >= 120000UL)) {
    switchbot_history::record(current);
    lastLoggedMs = now;
  }

  if (firstValid || valueChanged || metaChanged || periodicAgeTick) {
    displayedReading = current;
    displayedSensorIdx = idx;
    displayedSensorCount = count;
    if (firstValid) {
      forceFullCleanRefresh = true;
    }
    requestUpdate();
  }
}

void ThermometerActivity::render(RenderLock&&) {
  renderer.setOrientation(GfxRenderer::Orientation::Portrait);

  ThermometerViewConfig cfg{};
  cfg.useCelsius = SETTINGS.thermometerUseCelsius != 0;
  cfg.isScreensaver = false;
  cfg.isCachedReading = false;
  cfg.refreshMinutes = SETTINGS.thermometerRefreshMinutes == 0 ? 2 : SETTINGS.thermometerRefreshMinutes;
  cfg.clockFormat = SETTINGS.clockFormat;
  cfg.deviceBatteryPct = static_cast<int>(powerManager.getBatteryPercentage());
  cfg.sensorIndex = displayedSensorIdx;
  cfg.sensorCount = displayedSensorCount;
  cfg.nowMs = millis();

  thermometer_ui::renderDashboard(renderer, displayedReading, cfg);

  const char* unitToggleLabel = cfg.useCelsius ? "°F" : "°C";
  const auto labels = mappedInput.mapLabels(tr(STR_BACK), unitToggleLabel, "Refresh", tr(STR_THERMOMETER_SLEEP_NOW));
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
