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

constexpr uint32_t kRtcMagic = 0x53425449;       // "SBTI" (v2 dual-sensor RTC state)
constexpr uint32_t kRtcChartMagic = 0x53424349;  // "SBCI" (v2 dual-slot 12h chart)
constexpr int kMaxSensors = 8;

struct RawRtcBlob {
  uint32_t magic;
  RtcScreensaverState state;
};

struct RawRtcChartBlob {
  uint32_t magic;
  SwitchBotTempHistory12h charts[kThermometerSlots];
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
char g_preferredMac[18] = "";
char g_preferredMac2[18] = "";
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

    // 1. Check Service Data 0xFD3D (modern) or legacy 0x0D00 / 0x000D (older SwitchBot Meter firmware < v2.7).
    // Authoritative SwitchBot thermometer model bytes (low 7 bits):
    //   0x77 ('w') / 0x57 ('W') = Outdoor Meter (W3400010)
    //   0x54 ('T') / 0x74 ('t') = Meter (W0201600 / WoSensorTH)
    //   0x69 ('i') / 0x49 ('I') = Meter Plus (W2201500)
    //   0x34 ('4') / 0x35 ('5') = Meter Pro / Meter Pro CO2 (W4900000 / W4900010)
    std::string svc = dev->getServiceData(NimBLEUUID(static_cast<uint16_t>(0xFD3D)));
    if (svc.empty()) {
      svc = dev->getServiceData(NimBLEUUID(static_cast<uint16_t>(0x0D00)));
    }
    if (svc.empty()) {
      svc = dev->getServiceData(NimBLEUUID(static_cast<uint16_t>(0x000D)));
    }
    if (!svc.empty()) {
      const uint8_t model = static_cast<uint8_t>(svc[0]) & 0x7F;
      const bool isOutdoorOrPro = (model == 0x77 || model == 0x57 || model == 0x34 || model == 0x35);
      const bool isClassicMeter = (model == 0x54 || model == 0x74 || model == 0x69 || model == 0x49);
      if (isOutdoorOrPro && svc.size() >= 3) {
        confirmedMeter = true;
        const uint8_t bat = static_cast<uint8_t>(svc[2]) & 0x7F;
        if (bat <= 100) {
          battery = bat;
          gotBattery = true;
        }
        if (svc.size() >= 6) {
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
        }
      } else if (isClassicMeter && svc.size() >= 6) {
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

    // 2. Check Manufacturer Specific Data 0x0969 (modern) or 0x0059 (legacy SwitchBot firmware).
    // Supports 13B (11B payload), 14B (W3400010 / Meter Pro), and 16B (Meter Pro CO2) packets
    // with big-endian MAC verification in mfg[2..7].
    const uint8_t mfgCount = dev->getManufacturerDataCount();
    for (uint8_t i = 0; i < mfgCount; ++i) {
      const std::string mfg = dev->getManufacturerData(i);
      const bool isSwitchBotCid =
          mfg.size() >= 13 && mfg.size() <= 16 &&
          ((static_cast<uint8_t>(mfg[0]) == 0x69 && static_cast<uint8_t>(mfg[1]) == 0x09) ||
           (static_cast<uint8_t>(mfg[0]) == 0x59 && static_cast<uint8_t>(mfg[1]) == 0x00));
      if (isSwitchBotCid && mfgMacMatches(mfg, macBuf)) {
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
      // Known/pinned sensor MACs can decode one-way ADV_IND broadcasts immediately even at weak RSSI
      // when two-way active SCAN_RSP (0xFD3D / 0x0D00) packets fail to arrive.
      const bool isPinnedKnown =
          (g_preferredMac[0] != '\0' && std::strcmp(macBuf, g_preferredMac) == 0) ||
          (g_preferredMac2[0] != '\0' && std::strcmp(macBuf, g_preferredMac2) == 0);
      if (confirmedMeter || isPinnedKnown) {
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
      // Only expose as a valid thermometer reading once confirmed as a Meter (or pinned known MAC).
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

int findValidByMacLocked(const char* mac, int excludeIdx = -1) {
  if (!mac || mac[0] == '\0') return -1;
  for (int i = 0; i < g_sensorCount; ++i) {
    if (i == excludeIdx) continue;
    if (g_sensors[i].isConfirmedMeter && g_sensors[i].reading.valid &&
        std::strcmp(g_sensors[i].reading.mac, mac) == 0) {
      return i;
    }
  }
  return -1;
}

int findStrongestValidLocked(int excludeIdx = -1, const char* avoidMac = nullptr) {
  int bestIdx = -1;
  int8_t bestRssi = -128;
  for (int i = 0; i < g_sensorCount; ++i) {
    if (i == excludeIdx) continue;
    if (!g_sensors[i].isConfirmedMeter || !g_sensors[i].reading.valid) continue;
    if (avoidMac && avoidMac[0] != '\0' && std::strcmp(g_sensors[i].reading.mac, avoidMac) == 0) continue;
    if (bestIdx < 0 || g_sensors[i].reading.rssi > bestRssi) {
      bestIdx = i;
      bestRssi = g_sensors[i].reading.rssi;
    }
  }
  return bestIdx;
}

// Resolves primary (Indoor) and secondary (Outdoor) sensor indices without crossing preferred MACs.
void resolveSensorPairLocked(int& outPrimaryIdx, int& outSecondaryIdx) {
  outPrimaryIdx = -1;
  outSecondaryIdx = -1;
  if (g_sensorCount <= 0) return;

  // 1. Try explicit preferred MACs first so Indoor never accidentally claims Outdoor's MAC.
  outPrimaryIdx = findValidByMacLocked(g_preferredMac);
  outSecondaryIdx = findValidByMacLocked(g_preferredMac2, outPrimaryIdx);

  // 2. Fill primary with strongest unassigned meter if not pinned (or pinned MAC isn't set).
  if (outPrimaryIdx < 0 && g_preferredMac[0] == '\0') {
    outPrimaryIdx = findStrongestValidLocked(outSecondaryIdx, g_preferredMac2);
    if (outPrimaryIdx < 0) {
      outPrimaryIdx = findStrongestValidLocked(outSecondaryIdx);
    }
  }

  // 3. Fill secondary with strongest remaining meter (avoiding primary's pinned MAC).
  if (outSecondaryIdx < 0) {
    outSecondaryIdx = findStrongestValidLocked(outPrimaryIdx, g_preferredMac);
  }

  // 4. Fallback: if primary was pinned to a MAC not yet heard, and secondary didn't claim a meter,
  // leave primary empty (so caller falls back to RTC cache for primary rather than putting Outdoor in slot 0).
}

#endif  // FREEINK_CAP_BLE_HID_HOST

void ensureRtcValid() {
  if (g_rtcBlob.magic != kRtcMagic) {
    g_rtcBlob = RawRtcBlob{};
    g_rtcBlob.magic = kRtcMagic;
    g_rtcBlob.state.refreshMinutes = 2;
    g_rtcBlob.state.lastDeviceBatteryPct = -1;
    g_rtcBlob.state.lastWasCached = false;
    g_rtcBlob.state.lastWasCached2 = false;
  }
}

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
    for (int s = 0; s < kThermometerSlots; ++s) {
      initEmptyChart(g_rtcChartBlob.charts[s], nullptr);
    }
  }
}

}  // namespace

void setPreferredMacs(const char* preferredMac, const char* preferredMac2) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  normalizeMac(preferredMac, g_preferredMac, sizeof(g_preferredMac));
  normalizeMac(preferredMac2, g_preferredMac2, sizeof(g_preferredMac2));
  taskEXIT_CRITICAL(&g_mux);
#else
  (void)preferredMac;
  (void)preferredMac2;
#endif
}

bool startLiveScan(const char* preferredMac, const char* preferredMac2) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  normalizeMac(preferredMac, g_preferredMac, sizeof(g_preferredMac));
  normalizeMac(preferredMac2, g_preferredMac2, sizeof(g_preferredMac2));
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
  LOG_INF("SBT", "SwitchBot live BLE scan started (in=%s out=%s)",
          g_preferredMac[0] ? g_preferredMac : "auto", g_preferredMac2[0] ? g_preferredMac2 : "auto");
  return true;
#else
  (void)preferredMac;
  (void)preferredMac2;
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

bool getSensorPair(SwitchBotReading& outPrimary, SwitchBotReading& outSecondary, int* outCount) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  const int count = countConfirmedValidLocked();
  int idx0 = -1;
  int idx1 = -1;
  resolveSensorPairLocked(idx0, idx1);
  if (idx0 >= 0 && idx0 < g_sensorCount) {
    outPrimary = g_sensors[idx0].reading;
  } else {
    outPrimary = SwitchBotReading{};
  }
  if (idx1 >= 0 && idx1 < g_sensorCount) {
    outSecondary = g_sensors[idx1].reading;
  } else {
    outSecondary = SwitchBotReading{};
  }
  taskEXIT_CRITICAL(&g_mux);
  if (outCount) *outCount = count;
  return outPrimary.valid || outSecondary.valid;
#else
  outPrimary = SwitchBotReading{};
  outSecondary = SwitchBotReading{};
  if (outCount) *outCount = 0;
  return false;
#endif
}

bool swapSensorPair(char* outPrimaryMac, size_t cap0, char* outSecondaryMac, size_t cap1) {
#if FREEINK_CAP_BLE_HID_HOST
  taskENTER_CRITICAL(&g_mux);
  int idx0 = -1;
  int idx1 = -1;
  resolveSensorPairLocked(idx0, idx1);
  if (idx0 < 0 || idx1 < 0) {
    taskEXIT_CRITICAL(&g_mux);
    return false;
  }
  char mac0[18] = "";
  char mac1[18] = "";
  std::strncpy(mac0, g_sensors[idx0].reading.mac, sizeof(mac0) - 1);
  std::strncpy(mac1, g_sensors[idx1].reading.mac, sizeof(mac1) - 1);
  std::strncpy(g_preferredMac, mac1, sizeof(g_preferredMac) - 1);
  g_preferredMac[sizeof(g_preferredMac) - 1] = '\0';
  std::strncpy(g_preferredMac2, mac0, sizeof(g_preferredMac2) - 1);
  g_preferredMac2[sizeof(g_preferredMac2) - 1] = '\0';
  if (outPrimaryMac && cap0 > 0) {
    std::strncpy(outPrimaryMac, g_preferredMac, cap0 - 1);
    outPrimaryMac[cap0 - 1] = '\0';
  }
  if (outSecondaryMac && cap1 > 0) {
    std::strncpy(outSecondaryMac, g_preferredMac2, cap1 - 1);
    outSecondaryMac[cap1 - 1] = '\0';
  }
  taskEXIT_CRITICAL(&g_mux);
  return true;
#else
  (void)outPrimaryMac;
  (void)cap0;
  (void)outSecondaryMac;
  (void)cap1;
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
  if (idx >= 0 && !g_sensors[idx].reading.valid) {
    g_sensors[idx].isConfirmedMeter = true;
    g_sensors[idx].reading = reading;
    // Clear previous-boot millis() timestamp so scanOncePair() never mistakes seeded RTC data for a fresh packet.
    g_sensors[idx].reading.updatedAtMs = 0;
    std::strncpy(g_sensors[idx].reading.mac, macBuf, sizeof(g_sensors[idx].reading.mac) - 1);
  }
  taskEXIT_CRITICAL(&g_mux);
#else
  (void)reading;
#endif
}

bool getRecentSensorPair(SwitchBotReading& outPrimary, SwitchBotReading& outSecondary, bool& gotPrimary,
                         bool& gotSecondary, uint32_t maxAgeMs) {
  SwitchBotReading r0{};
  SwitchBotReading r1{};
  getSensorPair(r0, r1);
  const uint32_t now = millis();
  gotPrimary = r0.valid && r0.updatedAtMs > 0 && (now - r0.updatedAtMs <= maxAgeMs);
  gotSecondary = r1.valid && r1.updatedAtMs > 0 && (now - r1.updatedAtMs <= maxAgeMs);
  outPrimary = gotPrimary ? r0 : SwitchBotReading{};
  outSecondary = gotSecondary ? r1 : SwitchBotReading{};
  return gotPrimary || gotSecondary;
}

bool scanOncePair(const char* preferredMac, const char* preferredMac2, SwitchBotReading& outPrimary,
                  SwitchBotReading& outSecondary, bool& gotPrimary, bool& gotSecondary, uint32_t timeoutMs,
                  bool waitForBattery) {
#if FREEINK_CAP_BLE_HID_HOST
  outPrimary = SwitchBotReading{};
  outSecondary = SwitchBotReading{};
  gotPrimary = false;
  gotSecondary = false;

  // Clear prior readings' timestamps so we ONLY accept genuinely new BLE packets from this scan window.
  taskENTER_CRITICAL(&g_mux);
  for (int i = 0; i < g_sensorCount; ++i) {
    g_sensors[i].reading.updatedAtMs = 0;
    if (waitForBattery) {
      g_sensors[i].reading.hasBattery = false;
    }
  }
  taskEXIT_CRITICAL(&g_mux);

  const uint32_t startMs = std::max<uint32_t>(1, millis());
  if (!startLiveScan(preferredMac, preferredMac2)) {
    return false;
  }

  const bool expectSecond = (preferredMac2 != nullptr && preferredMac2[0] != '\0');
  uint32_t firstAnyValidMs = 0;
  uint32_t bothValidMs = 0;

  while (millis() - startMs < timeoutMs) {
    SwitchBotReading c0{};
    SwitchBotReading c1{};
    getSensorPair(c0, c1);

    if (c0.valid && c0.updatedAtMs >= startMs) {
      outPrimary = c0;
      gotPrimary = true;
    }
    if (c1.valid && c1.updatedAtMs >= startMs) {
      outSecondary = c1;
      gotSecondary = true;
    }

    const uint32_t now = millis();
    if ((gotPrimary || gotSecondary) && firstAnyValidMs == 0) {
      firstAnyValidMs = now;
    }

    if (gotPrimary && gotSecondary) {
      const bool batReady = !waitForBattery || (outPrimary.hasBattery && outSecondary.hasBattery);
      if (batReady) {
        break;  // Got both sensors (and batteries if requested); shut down BLE immediately.
      }
      if (bothValidMs == 0) {
        bothValidMs = now;
      } else if (now - bothValidMs >= 1200) {
        break;  // Grace period for 0xFD3D battery packets elapsed.
      }
    } else if (gotPrimary && !expectSecond) {
      // No second MAC is known yet: wait a brief 2.0s discovery window after primary arrives
      // so a second SwitchBot can still be found without burning the full timeout every wake.
      const bool primaryBatReady = !waitForBattery || outPrimary.hasBattery;
      if (primaryBatReady && firstAnyValidMs > 0 && (now - firstAnyValidMs >= 2000)) {
        break;
      }
    }

    delay(40);
  }

  stopScan(/*deinitBle=*/true);
  if (gotPrimary || gotSecondary) {
    LOG_INF("SBT", "Pair scan OK in %lu ms: in=%s(%.1fC %u%% rssi=%d) out=%s(%.1fC %u%% rssi=%d)",
            static_cast<unsigned long>(millis() - startMs), gotPrimary ? outPrimary.mac : "none",
            gotPrimary ? outPrimary.tempC : 0.0f, gotPrimary ? outPrimary.humidity : 0,
            gotPrimary ? outPrimary.rssi : 0, gotSecondary ? outSecondary.mac : "none",
            gotSecondary ? outSecondary.tempC : 0.0f, gotSecondary ? outSecondary.humidity : 0,
            gotSecondary ? outSecondary.rssi : 0);
  } else {
    LOG_INF("SBT", "Pair scan timed out after %lu ms", static_cast<unsigned long>(millis() - startMs));
  }
  return gotPrimary || gotSecondary;
#else
  (void)preferredMac;
  (void)preferredMac2;
  outPrimary = SwitchBotReading{};
  outSecondary = SwitchBotReading{};
  gotPrimary = false;
  gotSecondary = false;
  (void)timeoutMs;
  (void)waitForBattery;
  return false;
#endif
}

bool isRtcScreensaverActive() { return g_rtcBlob.magic == kRtcMagic && g_rtcBlob.state.active; }

const RtcScreensaverState& getRtcState() {
  ensureRtcValid();
  return g_rtcBlob.state;
}

void saveRtcScreensaverState(bool active, bool oneShot, bool useCelsius, uint8_t refreshMinutes, uint8_t clockFormat,
                             const char* targetMac, const char* targetMac2, const char* tzRule,
                             const SwitchBotReading& reading, const SwitchBotReading& reading2, uint16_t wakeCount,
                             int16_t deviceBatteryPct, bool wasCached, bool wasCached2) {
  g_rtcBlob.magic = kRtcMagic;
  auto& s = g_rtcBlob.state;
  s.active = active;
  s.oneShot = oneShot;
  s.useCelsius = useCelsius;
  s.refreshMinutes = refreshMinutes == 0 ? 2 : refreshMinutes;
  s.clockFormat = clockFormat;
  s.lastWasCached = wasCached;
  s.lastWasCached2 = wasCached2;
  s.lastDeviceBatteryPct = deviceBatteryPct;
  s.wakeCount = wakeCount;
  if (targetMac) {
    std::strncpy(s.targetMac, targetMac, sizeof(s.targetMac) - 1);
    s.targetMac[sizeof(s.targetMac) - 1] = '\0';
  } else {
    s.targetMac[0] = '\0';
  }
  if (targetMac2) {
    std::strncpy(s.targetMac2, targetMac2, sizeof(s.targetMac2) - 1);
    s.targetMac2[sizeof(s.targetMac2) - 1] = '\0';
  } else {
    s.targetMac2[0] = '\0';
  }
  if (tzRule) {
    std::strncpy(s.tzRule, tzRule, sizeof(s.tzRule) - 1);
    s.tzRule[sizeof(s.tzRule) - 1] = '\0';
  } else {
    s.tzRule[0] = '\0';
  }
  s.lastReading = reading;
  s.lastReading2 = reading2;
}

void clearRtcScreensaverActive() {
  if (g_rtcBlob.magic == kRtcMagic) {
    g_rtcBlob.state.active = false;
    g_rtcBlob.state.oneShot = false;
    g_rtcBlob.state.wakeCount = 0;
  }
}

void resetTempHistory12h(int slot, const char* mac) {
  ensureChartValid();
  if (slot < 0 || slot >= kThermometerSlots) return;
  initEmptyChart(g_rtcChartBlob.charts[slot], mac);
}

void swapTempHistory12h() {
  ensureChartValid();
  SwitchBotTempHistory12h tmp = g_rtcChartBlob.charts[0];
  g_rtcChartBlob.charts[0] = g_rtcChartBlob.charts[1];
  g_rtcChartBlob.charts[1] = tmp;
}

void ensureTempHistorySlot(int slot, const char* mac) {
  ensureChartValid();
  if (slot < 0 || slot >= kThermometerSlots) return;
  if (!mac || mac[0] == '\0') return;
  if (std::strcmp(g_rtcChartBlob.charts[slot].mac, mac) == 0) {
    return;  // Already holds this sensor's RTC history — preserve it!
  }
  const int other = 1 - slot;
  if (std::strcmp(g_rtcChartBlob.charts[other].mac, mac) == 0) {
    swapTempHistory12h();
    return;
  }
  initEmptyChart(g_rtcChartBlob.charts[slot], mac);
}

void recordTempHistorySample(int slot, const char* mac, int64_t epoch, float tempC) {
  if (slot < 0 || slot >= kThermometerSlots) return;
  if (!mac || mac[0] == '\0' || epoch < 1704067200) return;
  if (tempC < -50.0f || tempC > 100.0f) return;

  ensureChartValid();
  auto& c = g_rtcChartBlob.charts[slot];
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

const SwitchBotTempHistory12h& getTempHistory12h(int slot) {
  ensureChartValid();
  if (slot < 0 || slot >= kThermometerSlots) slot = 0;
  return g_rtcChartBlob.charts[slot];
}

void requestOneShotThermometerSleep(bool enable) { g_oneShotRequested = enable; }

bool isOneShotThermometerSleepRequested() { return g_oneShotRequested; }

}  // namespace switchbot
