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

constexpr uint32_t kRtcMagic = 0x53425448;  // "SBTH"
constexpr int kMaxSensors = 8;

struct RawRtcBlob {
  uint32_t magic;
  RtcScreensaverState state;
};

RTC_DATA_ATTR RawRtcBlob g_rtcBlob = {};

bool g_oneShotRequested = false;

#if FREEINK_CAP_BLE_HID_HOST

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
SwitchBotReading g_sensors[kMaxSensors] = {};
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
    if (std::strcmp(g_sensors[i].mac, mac) == 0) return i;
  }
  if (g_sensorCount < kMaxSensors) {
    int idx = g_sensorCount++;
    g_sensors[idx] = SwitchBotReading{};
    std::strncpy(g_sensors[idx].mac, mac, sizeof(g_sensors[idx].mac) - 1);
    if (g_preferredMac[0] != '\0' && std::strcmp(g_preferredMac, mac) == 0) {
      g_selectedIdx = idx;
    }
    return idx;
  }
  return -1;
}

int64_t currentEpochIfPlausible() {
  const time_t now = time(nullptr);
  // Treat epoch >= 2024-01-01 as a synced clock.
  return (now >= 1704067200) ? static_cast<int64_t>(now) : 0;
}

class SwitchBotScanCallbacks final : public NimBLEScanCallbacks {
 public:
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    if (!dev) return;

    bool gotTempHum = false;
    bool gotBattery = false;
    float tempC = 0.0f;
    uint8_t humidity = 0;
    uint8_t battery = 0;

    // 1. Check Service Data 0xFD3D (SwitchBot battery + model, and legacy Meter temp/hum)
    const NimBLEUUID sbUuid(static_cast<uint16_t>(0xFD3D));
    const std::string svc = dev->getServiceData(sbUuid);
    if (svc.size() >= 3) {
      const uint8_t model = static_cast<uint8_t>(svc[0]) & 0x7F;
      const uint8_t bat = static_cast<uint8_t>(svc[2]) & 0x7F;
      if (model == 0x77) {
        // Outdoor Meter (W3400010): battery in svc[2], temp/humidity in mfg 0x0969.
        if (bat <= 100) {
          battery = bat;
          gotBattery = true;
        }
      } else if ((model == 0x54 || model == 0x69) && svc.size() >= 6) {
        // Indoor Meter / Meter Plus: battery + temp + humidity all in 0xFD3D.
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
      }
    }

    // 2. Check Manufacturer Specific Data 0x0969 (Woan / SwitchBot Outdoor Meter W3400010)
    // In NimBLE-Arduino, bytes [0..1] are little-endian company ID (0x69, 0x09).
    // Bytes [2..7] are the 6-byte device MAC; [10]=frac, [11]=sign+int, [12]=humidity.
    const uint8_t mfgCount = dev->getManufacturerDataCount();
    for (uint8_t i = 0; i < mfgCount; ++i) {
      const std::string mfg = dev->getManufacturerData(i);
      if (mfg.size() >= 13 && static_cast<uint8_t>(mfg[0]) == 0x69 && static_cast<uint8_t>(mfg[1]) == 0x09) {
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

    if (!gotTempHum && !gotBattery) return;

    char macBuf[18];
    normalizeMac(dev->getAddress().toString().c_str(), macBuf, sizeof(macBuf));
    const uint8_t addrType = dev->getAddress().getType();
    const int8_t rssi = static_cast<int8_t>(dev->getRSSI());
    const uint32_t nowMs = millis();
    const int64_t nowEpoch = currentEpochIfPlausible();

    taskENTER_CRITICAL(&g_mux);
    const int idx = findOrCreateSensorLocked(macBuf);
    if (idx >= 0) {
      auto& s = g_sensors[idx];
      s.rssi = rssi;
      s.addrType = addrType;
      if (gotTempHum) {
        s.tempC = tempC;
        s.humidity = humidity;
        s.valid = true;
        s.updatedAtMs = nowMs;
        s.updatedEpoch = nowEpoch;
      }
      if (gotBattery) {
        s.battery = battery;
        s.hasBattery = true;
        if (s.valid) {
          s.updatedAtMs = nowMs;
          if (nowEpoch != 0) s.updatedEpoch = nowEpoch;
        }
      }
    }
    taskEXIT_CRITICAL(&g_mux);
  }
};

SwitchBotScanCallbacks g_scanCallbacks;

int resolveSelectedIndexLocked() {
  if (g_sensorCount <= 0) return -1;
  if (g_preferredMac[0] != '\0') {
    for (int i = 0; i < g_sensorCount; ++i) {
      if (std::strcmp(g_sensors[i].mac, g_preferredMac) == 0 && g_sensors[i].valid) return i;
    }
  }
  if (g_selectedIdx >= 0 && g_selectedIdx < g_sensorCount && g_sensors[g_selectedIdx].valid) {
    return g_selectedIdx;
  }
  for (int i = 0; i < g_sensorCount; ++i) {
    if (g_sensors[i].valid) {
      g_selectedIdx = i;
      return i;
    }
  }
  return 0;
}

#endif  // FREEINK_CAP_BLE_HID_HOST

void ensureRtcValid() {
  if (g_rtcBlob.magic != kRtcMagic) {
    g_rtcBlob = RawRtcBlob{};
    g_rtcBlob.magic = kRtcMagic;
    g_rtcBlob.state.refreshMinutes = 2;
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
  const int count = g_sensorCount;
  const int idx = resolveSelectedIndexLocked();
  bool hasValid = false;
  if (idx >= 0 && idx < g_sensorCount) {
    out = g_sensors[idx];
    hasValid = out.valid;
  } else {
    out = SwitchBotReading{};
  }
  taskEXIT_CRITICAL(&g_mux);
  if (outIndex) *outIndex = (idx >= 0) ? idx : 0;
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
  if (g_sensorCount <= 1) {
    taskEXIT_CRITICAL(&g_mux);
    return false;
  }
  g_selectedIdx = (g_selectedIdx + g_sensorCount + (delta >= 0 ? 1 : -1)) % g_sensorCount;
  std::strncpy(g_preferredMac, g_sensors[g_selectedIdx].mac, sizeof(g_preferredMac) - 1);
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
  if (!reading.valid || reading.mac[0] == '\0') return;
  char macBuf[18];
  normalizeMac(reading.mac, macBuf, sizeof(macBuf));
  taskENTER_CRITICAL(&g_mux);
  const int idx = findOrCreateSensorLocked(macBuf);
  if (idx >= 0 && !g_sensors[idx].valid) {
    g_sensors[idx] = reading;
    std::strncpy(g_sensors[idx].mac, macBuf, sizeof(g_sensors[idx].mac) - 1);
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
  // Clear prior readings' timestamps so we detect a fresh packet from this scan window.
  const uint32_t startMs = millis();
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
                             uint16_t wakeCount) {
  g_rtcBlob.magic = kRtcMagic;
  auto& s = g_rtcBlob.state;
  s.active = active;
  s.oneShot = oneShot;
  s.useCelsius = useCelsius;
  s.refreshMinutes = refreshMinutes == 0 ? 2 : refreshMinutes;
  s.clockFormat = clockFormat;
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

void requestOneShotThermometerSleep(bool enable) { g_oneShotRequested = enable; }

bool isOneShotThermometerSleepRequested() { return g_oneShotRequested; }

}  // namespace switchbot
