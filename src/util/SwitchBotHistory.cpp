#include "SwitchBotHistory.h"

#include <HalStorage.h>
#include <Logging.h>
#include <esp_attr.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace switchbot_history {
namespace {

constexpr uint32_t kHistoryMagic = 0x53424849;  // "SBHI"
constexpr uint16_t kCapacity = 60;              // 60 samples = 2 full hours @ 2 min interval
constexpr uint8_t kMaxMacs = 4;

#pragma pack(push, 1)
struct RtcSample {
  uint32_t epoch;    // Unix UTC seconds (0 if RTC clock not yet synced)
  int16_t tempC10;   // Tenths of degC (e.g. 223 = 22.3 C)
  uint8_t humidity;  // 0..100 %
  uint8_t battery;   // 0..100 % or 0xFF if unknown
  int8_t rssi;       // dBm
  uint8_t macIdx;    // index into macTable
};
#pragma pack(pop)

static_assert(sizeof(RtcSample) == 10, "RtcSample must stay compact for RTC SLOW RAM");

struct RtcHistoryBuffer {
  uint32_t magic;
  uint16_t count;
  uint8_t macCount;
  char macTable[kMaxMacs][18];
  RtcSample samples[kCapacity];
};

RTC_DATA_ATTR RtcHistoryBuffer g_hist = {};

void ensureInit() {
  if (g_hist.magic != kHistoryMagic || g_hist.count > kCapacity || g_hist.macCount > kMaxMacs) {
    g_hist = RtcHistoryBuffer{};
    g_hist.magic = kHistoryMagic;
  }
}

uint8_t internMac(const char* mac) {
  if (!mac || mac[0] == '\0') return 0xFF;
  for (uint8_t i = 0; i < g_hist.macCount; ++i) {
    if (std::strcmp(g_hist.macTable[i], mac) == 0) return i;
  }
  if (g_hist.macCount < kMaxMacs) {
    const uint8_t idx = g_hist.macCount++;
    std::strncpy(g_hist.macTable[idx], mac, sizeof(g_hist.macTable[idx]) - 1);
    g_hist.macTable[idx][sizeof(g_hist.macTable[idx]) - 1] = '\0';
    return idx;
  }
  return 0;
}

}  // namespace

bool record(const SwitchBotReading& reading) {
  if (!reading.valid) return false;
  ensureInit();

  // If buffer somehow overflows before a flush, drop oldest sample (shift left by 1).
  if (g_hist.count >= kCapacity) {
    std::memmove(&g_hist.samples[0], &g_hist.samples[1], sizeof(RtcSample) * (kCapacity - 1));
    g_hist.count = kCapacity - 1;
  }

  RtcSample s{};
  s.epoch = (reading.updatedEpoch >= 1704067200) ? static_cast<uint32_t>(reading.updatedEpoch) : 0;
  s.tempC10 = static_cast<int16_t>(std::lround(reading.tempC * 10.0f));
  s.humidity = reading.humidity;
  s.battery = reading.hasBattery ? reading.battery : 0xFF;
  s.rssi = reading.rssi;
  s.macIdx = internMac(reading.mac);

  g_hist.samples[g_hist.count++] = s;
  return true;
}

uint16_t pendingCount() {
  ensureInit();
  return g_hist.count;
}

bool shouldFlushInSleep() {
  ensureInit();
  return g_hist.count >= kCapacity;
}

bool flushToSd() {
  ensureInit();
  if (g_hist.count == 0) return true;

  if (!Storage.ensureDirectoryExists(kHistoryDir)) {
    LOG_ERR("SBT", "Failed to create %s", kHistoryDir);
    return false;
  }

  const bool needHeader = !Storage.exists(kHistoryPath);
  HalFile file = Storage.open(kHistoryPath, O_WRONLY | O_CREAT | O_APPEND);
  if (!file) {
    LOG_ERR("SBT", "Failed to open %s for append", kHistoryPath);
    return false;
  }

  if (needHeader || file.size() == 0) {
    file.println("timestamp_iso,epoch,mac,temp_f,temp_c,humidity_pct,battery_pct,rssi_dbm");
  }

  char line[128];
  char isoBuf[32];
  char batBuf[8];
  for (uint16_t i = 0; i < g_hist.count; ++i) {
    const auto& s = g_hist.samples[i];
    if (s.epoch >= 1704067200u) {
      const time_t t = static_cast<time_t>(s.epoch);
      struct tm tmLocal {};
      localtime_r(&t, &tmLocal);
      std::snprintf(isoBuf, sizeof(isoBuf), "%04d-%02d-%02dT%02d:%02d:%02d", tmLocal.tm_year + 1900,
                    tmLocal.tm_mon + 1, tmLocal.tm_mday, tmLocal.tm_hour, tmLocal.tm_min, tmLocal.tm_sec);
    } else {
      isoBuf[0] = '\0';
    }

    const float tempC = static_cast<float>(s.tempC10) * 0.1f;
    const float tempF = tempC * 9.0f / 5.0f + 32.0f;
    const char* mac = (s.macIdx < g_hist.macCount) ? g_hist.macTable[s.macIdx] : "";
    if (s.battery <= 100) {
      std::snprintf(batBuf, sizeof(batBuf), "%u", static_cast<unsigned>(s.battery));
    } else {
      batBuf[0] = '\0';
    }

    const int n = std::snprintf(line, sizeof(line), "%s,%lu,%s,%.1f,%.1f,%u,%s,%d\n", isoBuf,
                                static_cast<unsigned long>(s.epoch), mac, tempF, tempC,
                                static_cast<unsigned>(s.humidity), batBuf, static_cast<int>(s.rssi));
    if (n > 0) {
      file.write(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(n));
    }
  }

  file.flush();
  file.close();
  LOG_INF("SBT", "Flushed %u thermometer readings to %s", static_cast<unsigned>(g_hist.count), kHistoryPath);
  g_hist.count = 0;
  return true;
}

}  // namespace switchbot_history
