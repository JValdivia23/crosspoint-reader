#pragma once

#include <cstddef>
#include <cstdint>

struct SwitchBotReading {
  bool valid = false;
  bool hasBattery = false;
  float tempC = 0.0f;
  uint8_t humidity = 0;
  uint8_t battery = 0;
  int8_t rssi = 0;
  uint8_t addrType = 0;
  char mac[18] = "";
  uint32_t updatedAtMs = 0;
  int64_t updatedEpoch = 0;

  float tempF() const { return tempC * 9.0f / 5.0f + 32.0f; }
  bool roughlyEquals(const SwitchBotReading& other) const;
};

namespace switchbot {

struct RtcScreensaverState {
  bool active = false;
  bool oneShot = false;
  bool useCelsius = false;
  uint8_t refreshMinutes = 2;
  uint8_t clockFormat = 0;
  uint16_t wakeCount = 0;
  char targetMac[18] = "";
  char tzRule[64] = "";
  SwitchBotReading lastReading{};
};

// Live continuous BLE scan for SwitchBot thermometers (W3400010 / Meter / Meter Plus).
bool startLiveScan(const char* preferredMac = nullptr);
void stopScan(bool deinitBle = true);
bool isScanning();
// Pause/resume passive scan around a short NimBLE GATT history sync without tearing down NimBLE.
void pauseScanForGatt();
void resumeScanAfterGatt();

// Snapshot of currently selected sensor (or first detected if preferredMac is empty/unseen).
bool getSelectedReading(SwitchBotReading& out, int* outIndex = nullptr, int* outCount = nullptr);
// Cycle through discovered SwitchBot meters (delta = +1 or -1). Returns new MAC if any.
bool cycleSelectedDevice(int delta, char* outMac, size_t outMacCap);
// Update the cached "fresh" reading manually (e.g. from RTC memory).
void seedCachedReading(const SwitchBotReading& reading);
// True if we have a recent in-RAM reading from this boot (within maxAgeMs).
bool getRecentReading(SwitchBotReading& out, uint32_t maxAgeMs);

// Blocking one-shot scan (for SleepActivity & deep-sleep timer wakes).
// When waitForBattery is false, stops the instant temp+humidity arrive to halve BLE radio-on time.
bool scanOnce(const char* preferredMac, SwitchBotReading& out, uint32_t timeoutMs = 5500, bool waitForBattery = true);

// RTC-backed screensaver persistence across ESP32 deep sleep.
bool isRtcScreensaverActive();
const RtcScreensaverState& getRtcState();
void saveRtcScreensaverState(bool active, bool oneShot, bool useCelsius, uint8_t refreshMinutes, uint8_t clockFormat,
                             const char* targetMac, const char* tzRule, const SwitchBotReading& reading,
                             uint16_t wakeCount);
void clearRtcScreensaverActive();

// One-shot flag set when user triggers "Sleep" from inside ThermometerActivity.
void requestOneShotThermometerSleep(bool enable);
bool isOneShotThermometerSleepRequested();

}  // namespace switchbot
