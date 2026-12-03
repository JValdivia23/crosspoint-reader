#include "SwitchBotSensor.h"

#include <Arduino.h>
#include <BoardConfig.h>
#include <Logging.h>
#include <esp_attr.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

#if FREEINK_CAP_BLE_HID_HOST
#include <NimBLEDevice.h>
#endif

bool SwitchBotReading::roughlyEquals(const SwitchBotReading& other) const {
  if (valid != other.valid) return false;
  if (!valid) return true;
  if (std::fabs(tempC - other.tempC) >= 0.05f) return false;
  if (humidity != other.humidity) return false;
  if (hasBattery != other.hasBattery) return false;
  if (hasBattery && battery != other.battery) return false;
  return std::strcmp(mac, other.mac) == 0;
}

namespace switchbot {
namespace {

constexpr uint32_t kRtcMagic = 0x53425448;       // "SBTH"
constexpr uint32_t kRtcChartMagic = 0x53424348;  // "SBCH"
constexpr int kMaxSensors = 8;

struct RawRtcBlob {
  uint32_t magic;
  RtcScreensaverState state;
};

struct RawRtcChartBlob {
  uint32_t magic;
  SwitchBotTempHistory12h chart;
};

RTC_DATA_ATTR RawRtcBlob g_rtcBlob = {};
RTC_DATA_ATTR RawRtcChartBlob g_rtcChartBlob = {};

bool g_oneShotRequested = false;

#if FREEINK_CAP_BLE_HID_HOST

struct SensorSlot {
  SwitchBotReading reading{};
  bool isConfirmedMeter = false;  // Set ONLY by 0xFD3D model 0x77 (W3400010), 0x54 (Meter), or 0x69 (Meter Plus)
  bool hasPendingTemp = false;
  float pendingTempC = 0.0f;
  uint8_t pendingHum = 0;
};

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
SensorSlot g_sensors[kMaxSensors] = {};
int g_sensorCount = 0;
int g_selectedIdx = 0;
char g_preferredMac[18] = "";
bool g_scanning = false;
bool g_weInitializedBle = false;

void normalizeMac(const char* src, char* dst, size_t cap) {
  if (!dst || cap == 0) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  size_t i = 0;
  for (; src[i] != '\0' && i + 1 < cap; ++i) {
    dst[i] = static_cast<char>(std::toupper(static_cast<unsigned char>(src[i])));
  }
  dst[i] = '\0';
}

int findOrCreateSensorLocked(const char* mac) {
  for (int i = 0; i < g_sensorCount; ++i) {
    if (std::strcmp(g_sensors[i].reading.mac, mac) == 0) return i;
  }
  if (g_sensorCount < kMaxSensors) {
    int idx = g_sensorCount++;
    g_sensors[idx] = SensorSlot{};
    std::strncpy(g_sensors[idx].reading.mac, mac, sizeof(g_sensors[idx].reading.mac) - 1);
    return idx;
  }
  // If full, evict any unconfirmed non-meter slot so real meters always fit.
  for (int i = 0; i < g_sensorCount; ++i) {
    if (!g_sensors[i].isConfirmedMeter) {
      g_sensors[i] = SensorSlot{};
      std::strncpy(g_sensors[i].reading.mac, mac, sizeof(g_sensors[i].reading.mac) - 1);
      return i;
    }
  }
  return -1;
}

int64_t currentEpochIfPlausible() {
  const time_t now = time(nullptr);
  // Treat epoch >= 2024-01-01 as a synced clock.
  return (now >= 1704067200) ? static_cast<int64_t>(now) : 0;
}

bool mfgMacMatches(const std::string& mfg, const char* macStr) {
  // mfg[2..7] holds the 6-byte device MAC in big-endian order for SwitchBot W3400010.
  if (mfg.size() < 8 || !macStr || std::strlen(macStr) < 17) return false;
  char expected[18];
  std::snprintf(expected, sizeof(expected), "%02X:%02X:%02X:%02X:%02X:%02X", static_cast<unsigned>(uint8_t(mfg[2])),
                static_cast<unsigned>(uint8_t(mfg[3])), static_cast<unsigned>(uint8_t(mfg[4])),
                static_cast<unsigned>(uint8_t(mfg[5])), static_cast<unsigned>(uint8_t(mfg[6])),
                static_cast<unsigned>(uint8_t(mfg[7])));
  return std::strcmp(expected, macStr) == 0;
}

class SwitchBotScanCallbacks final : public NimBLEScanCallbacks {
 public:
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev) return;

    bool confirmedMeter = false;
    bool rejectedNonMeter = false;
    bool gotTempHum = false;
    bool gotBattery = false;
    float tempC = 0.0f;
    uint8_t humidity = 0;
    uint8_t battery = 0;

    // 1. Check Service Data 0xFD3D (authoritative SwitchBot device model + battery).
    // Non-thermometer SwitchBot devices (locks, hubs, motion sensors) also use 0x0969
    // with timestamps/flags in bytes 8..12, so we MUST gate on 0xFD3D model bytes:
    //   0x77 ('w') = Outdoor Meter (W3400010)
    //   0x54 ('T') = Meter
    //   0x69 ('i') = Meter Plus
    const NimBLEUUID sbUuid(static_cast<uint16_t>(0xFD3D));
    const std::string svc = dev->getServiceData(sbUuid);
    if (!svc.empty()) {
      const uint8_t model = static_cast<uint8_t>(svc[0]) & 0x7F;
      if (model == 0x77 && svc.size() >= 3) {
        confirmedMeter = true;
        const uint8_t bat = static_cast<uint8_t>(svc[2]) & 0x7F;
        if (bat <= 100) {
          battery = bat;
          gotBattery = true;
        }
      } else if ((model == 0x54 || model == 0x69) && svc.size() >= 6) {
        confirmedMeter = true;
        const uint8_t bat = static_cast<uint8_t>(svc[2]) & 0x7F;
        const uint8_t b3 = static_cast<uint8_t>(svc[3]);
        const uint8_t b4 = static_cast<uint8_t>(svc[4]);
        const uint8_t b5 = static_cast<uint8_t>(svc[5]);
        const float mag = static_cast<float>(b4 & 0x7F) + static_cast<float>(b3 & 0x0F) * 0.1f;
        const float t = (b4 & 0x80) ? mag : -mag;
        const uint8_t h = b5 & 0x7F;
        if (h <= 100 && t >= -40.0f && t <= 85.0f) {
          tempC = t;
          humidity = h;
          gotTempHum = true;
        }
        if (bat <= 100) {
          battery = bat;
          gotBattery = true;
        }
      } else {
        rejectedNonMeter = true;
      }
    }

    if (rejectedNonMeter) return;

    char macBuf[18];
    normalizeMac(dev->getAddress().toString().c_str(), macBuf, sizeof(macBuf));

    // 2. Check Manufacturer Specific Data 0x0969 (Woan / SwitchBot Outdoor Meter W3400010).
    // W3400010 payload is strictly 14 bytes in NimBLE: 2B company ID (0x69, 0x09) + 6B MAC + 6B sensor data.
    const uint8_t mfgCount = dev->getManufacturerDataCount();
    for (uint8_t i = 0; i < mfgCount; ++i) {
      const std::string mfg = dev->getManufacturerData(i);
      if (mfg.size() == 14 && static_cast<uint8_t>(mfg[0]) == 0x69 && static_cast<uint8_t>(mfg[1]) == 0x09 &&
          mfgMacMatches(mfg, macBuf)) {
        const uint8_t b10 = static_cast<uint8_t>(mfg[10]);
        const uint8_t b11 = static_cast<uint8_t>(mfg[11]);
        const uint8_t b12 = static_cast<uint8_t>(mfg[12]);
        const float mag = static_cast<float>(b11 & 0x7F) + static_cast<float>(b10 & 0x0F) * 0.1f;
        const float t = (b11 & 0x80) ? mag : -mag;
        const uint8_t h = b12 & 0x7F;
        if (h <= 100 && t >= -40.0f && t <= 85.0f) {
          tempC = t;
          humidity = h;
          gotTempHum = true;
          break;
        }
      }
    }

    if (!confirmedMeter && !gotTempHum) return;

    const uint8_t addrType = dev->getAddress().getType();
    const int8_t rssi = static_cast<int8_t>(dev->getRSSI());
    const uint32_t nowMs = millis();
    const int64_t nowEpoch = currentEpochIfPlausible();

    taskENTER_CRITICAL(&g_mux);
    const int idx = findOrCreateSensorLocked(macBuf);
    if (idx >= 0) {
      auto& slot = g_sensors[idx];
      auto& s = slot.reading;
      s.rssi = rssi;
      s.addrType = addrType;
      if (confirmedMeter) {
        slot.isConfirmedMeter = true;
      }
      if (gotBattery) {
        s.battery = battery;
        s.hasBattery = true;
      }
      if (gotTempHum) {
        slot.pendingTempC = tempC;
        slot.pendingHum = humidity;
        slot.hasPendingTemp = true;
      }
      // Only expose as a valid thermometer reading once 0xFD3D has confirmed this MAC is a Meter!
      if (slot.isConfirmedMeter && slot.hasPendingTemp) {
        s.tempC = slot.pendingTempC;
        s.humidity = slot.pendingHum;
        s.valid = true;
        s.updatedAtMs = nowMs;
        if (nowEpoch != 0) s.updatedEpoch = nowEpoch;
      }
    }
    taskEXIT_CRITICAL(&g_mux);
  }
};

SwitchBotScanCallbacks g_scanCallbacks;

int countConfirmedValidLocked() {
  int n = 0;
  for (int i = 0; i < g_sensorCount; ++i) {
    if (g_sensors[i].isConfirmedMeter && g_sensors[i].reading.valid) ++n;
  }
  return n;
}

int resolveSelectedIndexLocked() {
  if (g_sensorCount <= 0) return -1;
  if (g_preferredMac[0] != '\0') {
    for (int i = 0; i < g_sensorCount; ++i) {
      if (g_sensors[i].isConfirmedMeter && g_sensors[i].reading.valid &&
          std::strcmp(g_sensors[i].reading.mac, g_preferredMac) == 0) {
        g_selectedIdx = i;
        return i;
      }
    }
  }
  if (g_selectedIdx >= 0 && g_selectedIdx < g_sensorCount && g_sensors[g_selectedIdx].isConfirmedMeter &&
      g_sensors[g_selectedIdx].reading.valid) {
    return g_selectedIdx;
  }
  // Pick the strongest-RSSI confirmed meter by default.
  int bestIdx = -1;
  int8_t bestRssi = -128;
  for (int i = 0; i < g_sensorCount; ++i) {
    if (g_sensors[i].isConfirmedMeter && g_sensors[i].reading.valid) {
      if (bestIdx < 0 || g_sensors[i].reading.rssi > bestRssi) {
        bestIdx = i;
        bestRssi = g_sensors[i].reading.rssi;
      }
    }
  }
  if (bestIdx >= 0) {
    g_selectedIdx = bestIdx;
  }
  return bestIdx;
}

#endif  // FREEINK_CAP_BLE_HID_HOST

void ensureRtcValid() {
  if (g_rtcBlob.magic != kRtcMagic) {
    g_rtcBlob = RawRtcBlob{};
    g_rtcBlob.magic = kRtcMagic;
    g_rtcBlob.state.refreshMinutes = 2;
    g_rtcBlob.state.lastDeviceBatteryPct = -1;
    g_rtcBlob.state.lastWasCached = false;
  }
}

}  // namespace

bool startLiveScan(const char* preferredMac) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  normalizeMac(preferredMac, g_preferredMac, sizeof(g_preferredMac));
  taskEXIT_CRITICAL(&g_mux);

  if (!NimBLEDevice::isInitialized()) {
    if (!NimBLEDevice::init("")) {
      LOG_ERR("SBT", "NimBLEDevice::init failed");
      return false;
    }
    g_weInitializedBle = true;
  } else {
    g_weInitializedBle = false;
  }

  NimBLEScan* scan = NimBLEDevice::getScan();
  if (!scan) return false;
  if (scan->isScanning()) scan->stop();

  scan->setScanCallbacks(&g_scanCallbacks, /*wantDuplicates=*/true);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->setMaxResults(0);

  if (!scan->start(0, false, true)) {
    LOG_ERR("SBT", "NimBLEScan::start failed");
    return false;
  }
  g_scanning = true;
  LOG_INF("SBT", "SwitchBot live BLE scan started (preferred=%s)",
          g_preferredMac[0] ? g_preferredMac : "auto");
  return true;
#else
  (void)preferredMac;
  return false;
#endif
}

void stopScan(bool deinitBle) {
#if FREEINK_CAP_BLE_HID_HOST
  if (NimBLEDevice::isInitialized()) {
    NimBLEScan* scan = NimBLEDevice::getScan();
    if (scan) {
      if (scan->isScanning()) scan->stop();
      scan->setScanCallbacks(nullptr, false);
    }
    if (deinitBle && g_weInitializedBle) {
      NimBLEDevice::deinit(true);
      g_weInitializedBle = false;
    }
  }
  g_scanning = false;
#else
  (void)deinitBle;
#endif
}

bool isScanning() {
#if FREEINK_CAP_BLE_HID_HOST
  return g_scanning;
#else
  return false;
#endif
}

void pauseScanForGatt() {
#if FREEINK_CAP_BLE_HID_HOST
  if (NimBLEDevice::isInitialized()) {
    NimBLEScan* scan = NimBLEDevice::getScan();
    if (scan && scan->isScanning()) {
      scan->stop();
    }
  }
  g_scanning = false;
#endif
}

void resumeScanAfterGatt() {
#if FREEINK_CAP_BLE_HID_HOST
  if (!NimBLEDevice::isInitialized()) return;
  NimBLEScan* scan = NimBLEDevice::getScan();
  if (!scan) return;
  scan->setScanCallbacks(&g_scanCallbacks, /*wantDuplicates=*/true);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->setMaxResults(0);
  if (scan->start(0, false, true)) {
    g_scanning = true;
  }
#endif
}

bool getSelectedReading(SwitchBotReading& out, int* outIndex, int* outCount) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  const int count = countConfirmedValidLocked();
  const int idx = resolveSelectedIndexLocked();
  int confirmedPos = 0;
  bool hasValid = false;
  if (idx >= 0 && idx < g_sensorCount && g_sensors[idx].isConfirmedMeter && g_sensors[idx].reading.valid) {
    out = g_sensors[idx].reading;
    hasValid = true;
    for (int i = 0; i < idx; ++i) {
      if (g_sensors[i].isConfirmedMeter && g_sensors[i].reading.valid) ++confirmedPos;
    }
  } else {
    out = SwitchBotReading{};
  }
  taskEXIT_CRITICAL(&g_mux);
  if (outIndex) *outIndex = confirmedPos;
  if (outCount) *outCount = count;
  return hasValid;
#else
  out = SwitchBotReading{};
  if (outIndex) *outIndex = 0;
  if (outCount) *outCount = 0;
  return false;
#endif
}

bool cycleSelectedDevice(int delta, char* outMac, size_t outMacCap) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  int validIndices[kMaxSensors];
  int validCount = 0;
  int currentPos = 0;
  for (int i = 0; i < g_sensorCount; ++i) {
    if (g_sensors[i].isConfirmedMeter && g_sensors[i].reading.valid) {
      if (i == g_selectedIdx) currentPos = validCount;
      validIndices[validCount++] = i;
    }
  }
  if (validCount <= 1) {
    taskEXIT_CRITICAL(&g_mux);
    return false;
  }
  const int nextPos = (currentPos + validCount + (delta >= 0 ? 1 : -1)) % validCount;
  g_selectedIdx = validIndices[nextPos];
  std::strncpy(g_preferredMac, g_sensors[g_selectedIdx].reading.mac, sizeof(g_preferredMac) - 1);
  g_preferredMac[sizeof(g_preferredMac) - 1] = '\0';
  if (outMac && outMacCap > 0) {
    std::strncpy(outMac, g_preferredMac, outMacCap - 1);
    outMac[outMacCap - 1] = '\0';
  }
  taskEXIT_CRITICAL(&g_mux);
  return true;
#else
  (void)delta;
  (void)outMac;
  (void)outMacCap;
  return false;
#endif
}

void seedCachedReading(const SwitchBotReading& reading) {
#if FREEINK_CAP_BLE_HID_HOST
  if (!reading.valid || !reading.hasBattery || reading.mac[0] == '\0') return;
  char macBuf[18];
  normalizeMac(reading.mac, macBuf, sizeof(macBuf));
  taskENTER_CRITICAL(&g_mux);
  const int idx = findOrCreateSensorLocked(macBuf);
  if (idx >= 0 && !g_sensors[idx].reading.valid) {
    g_sensors[idx].isConfirmedMeter = true;
    g_sensors[idx].reading = reading;
    // Clear previous-boot millis() timestamp so scanOnce() never mistakes seeded RTC data for a fresh packet.
    g_sensors[idx].reading.updatedAtMs = 0;
    std::strncpy(g_sensors[idx].reading.mac, macBuf, sizeof(g_sensors[idx].reading.mac) - 1);
  }
  taskEXIT_CRITICAL(&g_mux);
#else
  (void)reading;
#endif
}

bool getRecentReading(SwitchBotReading& out, uint32_t maxAgeMs) {
  SwitchBotReading r{};
  if (!getSelectedReading(r)) return false;
  if (r.updatedAtMs == 0) return false;
  if (millis() - r.updatedAtMs > maxAgeMs) return false;
  out = r;
  return true;
}

bool scanOnce(const char* preferredMac, SwitchBotReading& out, uint32_t timeoutMs, bool waitForBattery) {
#if FREEINK_CAP_BLE_HID_HOST
  // Clear prior readings' timestamps so we ONLY accept a genuinely new BLE packet from this scan window.
  taskENTER_CRITICAL(&g_mux);
  for (int i = 0; i < g_sensorCount; ++i) {
    g_sensors[i].reading.updatedAtMs = 0;
    if (waitForBattery) {
      g_sensors[i].reading.hasBattery = false;
    }
  }
  taskEXIT_CRITICAL(&g_mux);

  const uint32_t startMs = std::max<uint32_t>(1, millis());
  if (!startLiveScan(preferredMac)) {
    return false;
  }

  uint32_t firstValidMs = 0;
  bool gotFresh = false;
  while (millis() - startMs < timeoutMs) {
    SwitchBotReading candidate{};
    if (getSelectedReading(candidate) && candidate.updatedAtMs >= startMs) {
      out = candidate;
      gotFresh = true;
      if (!waitForBattery || candidate.hasBattery) {
        break;  // Got everything needed; shut down BLE immediately to save energy.
      }
      if (firstValidMs == 0) {
        firstValidMs = millis();
      } else if (millis() - firstValidMs >= 1200) {
        break;  // Grace period for 0xFD3D battery packet elapsed; temp/humidity is fresh.
      }
    }
    delay(40);
  }

  stopScan(/*deinitBle=*/true);
  if (gotFresh) {
    LOG_INF("SBT", "One-shot scan OK in %lu ms: %s %.1fC %u%% bat=%s%u%% rssi=%d",
            static_cast<unsigned long>(millis() - startMs), out.mac, out.tempC, out.humidity,
            out.hasBattery ? "" : "?", out.battery, out.rssi);
  } else {
    LOG_INF("SBT", "One-shot scan timed out after %lu ms", static_cast<unsigned long>(millis() - startMs));
  }
  return gotFresh;
#else
  (void)preferredMac;
  (void)out;
  (void)timeoutMs;
  (void)waitForBattery;
  return false;
#endif
}

bool isRtcScreensaverActive() {
  return g_rtcBlob.magic == kRtcMagic && g_rtcBlob.state.active;
}

const RtcScreensaverState& getRtcState() {
  ensureRtcValid();
  return g_rtcBlob.state;
}

void saveRtcScreensaverState(bool active, bool oneShot, bool useCelsius, uint8_t refreshMinutes, uint8_t clockFormat,
                             const char* targetMac, const char* tzRule, const SwitchBotReading& reading,
                             uint16_t wakeCount, int16_t deviceBatteryPct, bool wasCached) {
  g_rtcBlob.magic = kRtcMagic;
  auto& s = g_rtcBlob.state;
  s.active = active;
  s.oneShot = oneShot;
  s.useCelsius = useCelsius;
  s.refreshMinutes = refreshMinutes == 0 ? 2 : refreshMinutes;
  s.clockFormat = clockFormat;
  s.lastWasCached = wasCached;
  s.lastDeviceBatteryPct = deviceBatteryPct;
  s.wakeCount = wakeCount;
  if (targetMac) {
    std::strncpy(s.targetMac, targetMac, sizeof(s.targetMac) - 1);
    s.targetMac[sizeof(s.targetMac) - 1] = '\0';
  } else {
    s.targetMac[0] = '\0';
  }
  if (tzRule) {
    std::strncpy(s.tzRule, tzRule, sizeof(s.tzRule) - 1);
    s.tzRule[sizeof(s.tzRule) - 1] = '\0';
  } else {
    s.tzRule[0] = '\0';
  }
  s.lastReading = reading;
}

void clearRtcScreensaverActive() {
  if (g_rtcBlob.magic == kRtcMagic) {
    g_rtcBlob.state.active = false;
    g_rtcBlob.state.oneShot = false;
    g_rtcBlob.state.wakeCount = 0;
  }
}

namespace {
void initEmptyChart(SwitchBotTempHistory12h& c, const char* mac) {
  std::memset(&c, 0, sizeof(c));
  if (mac && mac[0] != '\0') {
    std::strncpy(c.mac, mac, sizeof(c.mac) - 1);
    c.mac[sizeof(c.mac) - 1] = '\0';
  }
  for (int i = 0; i < kChartBucketCount; ++i) {
    c.tempTenthsC[i] = kChartEmptySample;
  }
}

void ensureChartValid() {
  if (g_rtcChartBlob.magic != kRtcChartMagic) {
    g_rtcChartBlob.magic = kRtcChartMagic;
    initEmptyChart(g_rtcChartBlob.chart, nullptr);
  }
}
}  // namespace

void resetTempHistory12h(const char* mac) {
  g_rtcChartBlob.magic = kRtcChartMagic;
  initEmptyChart(g_rtcChartBlob.chart, mac);
}

void recordTempHistorySample(const char* mac, int64_t epoch, float tempC) {
  if (!mac || mac[0] == '\0' || epoch < 1704067200) return;
  if (tempC < -50.0f || tempC > 100.0f) return;

  ensureChartValid();
  auto& c = g_rtcChartBlob.chart;
  if (c.mac[0] == '\0' || std::strcmp(c.mac, mac) != 0) {
    initEmptyChart(c, mac);
  }

  const int64_t bucket = epoch / kChartBucketSeconds;
  const int16_t tenths = static_cast<int16_t>(std::lround(tempC * 10.0f));

  if (c.latestBucket == 0) {
    c.latestBucket = bucket;
    c.tempTenthsC[kChartBucketCount - 1] = tenths;
    return;
  }

  if (bucket > c.latestBucket) {
    const int64_t shift64 = bucket - c.latestBucket;
    if (shift64 >= kChartBucketCount) {
      for (int i = 0; i < kChartBucketCount; ++i) {
        c.tempTenthsC[i] = kChartEmptySample;
      }
    } else {
      const int shift = static_cast<int>(shift64);
      std::memmove(&c.tempTenthsC[0], &c.tempTenthsC[shift],
                   static_cast<size_t>(kChartBucketCount - shift) * sizeof(int16_t));
      for (int i = kChartBucketCount - shift; i < kChartBucketCount; ++i) {
        c.tempTenthsC[i] = kChartEmptySample;
      }
    }
    c.latestBucket = bucket;
    c.tempTenthsC[kChartBucketCount - 1] = tenths;
    return;
  }

  const int64_t ageBuckets = c.latestBucket - bucket;
  if (ageBuckets >= 0 && ageBuckets < kChartBucketCount) {
    c.tempTenthsC[kChartBucketCount - 1 - static_cast<int>(ageBuckets)] = tenths;
  }
}

const SwitchBotTempHistory12h& getTempHistory12h() {
  ensureChartValid();
  return g_rtcChartBlob.chart;
}

void requestOneShotThermometerSleep(bool enable) { g_oneShotRequested = enable; }

bool isOneShotThermometerSleepRequested() { return g_oneShotRequested; }

}  // namespace switchbot
