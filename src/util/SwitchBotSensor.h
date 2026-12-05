#pragma once

#include <climits>
#include <cstddef>
#include <cstdint>

constexpr int kChartBucketCount = 72;         // 72 x 10 min = 12 hours
constexpr int32_t kChartBucketSeconds = 600;  // 10-minute resolution
constexpr int16_t kChartEmptySample = INT16_MIN;
constexpr int kThermometerSlots = 2;          // Slot 0 = Primary (Indoor), Slot 1 = Secondary (Outdoor)

struct SwitchBotTempHistory12h {
  char mac[18] = "";
  int64_t latestBucket = 0;  // epoch / 600 corresponding to tempTenthsC[kChartBucketCount - 1]
  int16_t tempTenthsC[kChartBucketCount]{};

  int validCount() const {
    int n = 0;
    for (int i = 0; i < kChartBucketCount; ++i) {
      if (tempTenthsC[i] != kChartEmptySample) ++n;
    }
    return n;
  }
};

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
  bool lastWasCached = false;
  bool lastWasCached2 = false;
  int16_t lastDeviceBatteryPct = -1;
  uint16_t wakeCount = 0;
  char targetMac[18] = "";
  char targetMac2[18] = "";
  char tzRule[64] = "";
  SwitchBotReading lastReading{};
  SwitchBotReading lastReading2{};
};

// Live continuous BLE scan for SwitchBot thermometers (W3400010 / Meter / Meter Plus).
bool startLiveScan(const char* preferredMac = nullptr, const char* preferredMac2 = nullptr);
void stopScan(bool deinitBle = true);
bool isScanning();
// Pause/resume passive scan around a short NimBLE GATT history sync without tearing down NimBLE.
void pauseScanForGatt();
void resumeScanAfterGatt();

// Snapshot of primary (Indoor) and secondary (Outdoor) sensors.
// Primary prefers preferredMac, else strongest-RSSI confirmed meter.
// Secondary prefers preferredMac2, else strongest remaining confirmed meter.
bool getSensorPair(SwitchBotReading& outPrimary, SwitchBotReading& outSecondary, int* outCount = nullptr);
// Swap primary <-> secondary MAC assignments. Returns true if both slots exist and were swapped.
bool swapSensorPair(char* outPrimaryMac, size_t cap0, char* outSecondaryMac, size_t cap1);
// Update the cached "fresh" reading manually (e.g. from RTC memory).
void seedCachedReading(const SwitchBotReading& reading);
// Snapshot recent in-RAM readings from this boot (within maxAgeMs) for both slots.
bool getRecentSensorPair(SwitchBotReading& outPrimary, SwitchBotReading& outSecondary, bool& gotPrimary,
                         bool& gotSecondary, uint32_t maxAgeMs);

// Blocking one-shot scan for up to two sensors (SleepActivity & deep-sleep timer wakes).
// When waitForBattery is false, stops once temperature+humidity arrive to save BLE radio time.
bool scanOncePair(const char* preferredMac, const char* preferredMac2, SwitchBotReading& outPrimary,
                  SwitchBotReading& outSecondary, bool& gotPrimary, bool& gotSecondary, uint32_t timeoutMs = 5500,
                  bool waitForBattery = true);

// RTC-backed screensaver persistence across ESP32 deep sleep.
bool isRtcScreensaverActive();
const RtcScreensaverState& getRtcState();
void saveRtcScreensaverState(bool active, bool oneShot, bool useCelsius, uint8_t refreshMinutes, uint8_t clockFormat,
                             const char* targetMac, const char* targetMac2, const char* tzRule,
                             const SwitchBotReading& reading, const SwitchBotReading& reading2, uint16_t wakeCount,
                             int16_t deviceBatteryPct = -1, bool wasCached = false, bool wasCached2 = false);
void clearRtcScreensaverActive();

// RTC-backed 12-hour temperature sparkline buffers (2 slots, survives deep sleep with zero SD I/O).
void resetTempHistory12h(int slot, const char* mac = nullptr);
void ensureTempHistorySlot(int slot, const char* mac);
void swapTempHistory12h();
void recordTempHistorySample(int slot, const char* mac, int64_t epoch, float tempC);
const SwitchBotTempHistory12h& getTempHistory12h(int slot);
// Update preferred MAC pins without restarting the active BLE scan.
void setPreferredMacs(const char* preferredMac, const char* preferredMac2);

// One-shot flag set when user triggers "Sleep" from inside ThermometerActivity.
void requestOneShotThermometerSleep(bool enable);
bool isOneShotThermometerSleepRequested();

}  // namespace switchbot
