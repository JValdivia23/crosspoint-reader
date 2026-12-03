#include "SwitchBotHistory.h"

#include <Arduino.h>
#include <BoardConfig.h>
#include <HalGPIO.h>
#include <HalStorage.h>
#include <Logging.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "SwitchBotSensor.h"

#if FREEINK_CAP_BLE_HID_HOST
#include <NimBLEDevice.h>
#endif

namespace switchbot_history {
namespace {

constexpr const char* kServiceUuid = "cba20d00-224d-11e6-9fb8-0002a5d5c51b";
constexpr const char* kWriteUuid = "cba20002-224d-11e6-9fb8-0002a5d5c51b";
constexpr const char* kNotifyUuid = "cba20003-224d-11e6-9fb8-0002a5d5c51b";

portMUX_TYPE g_statusMux = portMUX_INITIALIZER_UNLOCKED;
SyncStatus g_status{};
std::atomic<bool> g_running{false};
std::atomic<bool> g_cancel{false};
TaskHandle_t g_taskHandle = nullptr;

struct SyncParams {
  char mac[18];
  uint8_t addrType;
  int8_t batteryPct;
  int8_t rssi;
};

SyncParams g_params{};

void setStatus(SyncPhase phase, uint32_t fetched, uint32_t total, uint32_t lastEpoch, const char* detail) {
  taskENTER_CRITICAL(&g_statusMux);
  g_status.phase = phase;
  g_status.fetchedCount = fetched;
  g_status.totalCount = total;
  g_status.lastSyncedEpoch = lastEpoch;
  std::strncpy(g_status.mac, g_params.mac, sizeof(g_status.mac) - 1);
  g_status.mac[sizeof(g_status.mac) - 1] = '\0';
  if (detail) {
    std::strncpy(g_status.detail, detail, sizeof(g_status.detail) - 1);
    g_status.detail[sizeof(g_status.detail) - 1] = '\0';
  } else {
    g_status.detail[0] = '\0';
  }
  taskEXIT_CRITICAL(&g_statusMux);
}

uint32_t loadLastSyncedEpoch(const char* mac) {
  if (!Storage.exists(kSyncStatePath)) return 0;
  std::string content;
  if (!Storage.readFileToString("SBT", kSyncStatePath, 2048, content)) return 0;

  size_t pos = 0;
  while (pos < content.size()) {
    size_t nl = content.find('\n', pos);
    if (nl == std::string::npos) nl = content.size();
    std::string line = content.substr(pos, nl - pos);
    pos = nl + 1;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const size_t sp = line.find(' ');
    if (sp == std::string::npos) continue;
    if (line.compare(0, sp, mac) == 0) {
      return static_cast<uint32_t>(std::strtoul(line.c_str() + sp + 1, nullptr, 10));
    }
  }
  return 0;
}

void saveLastSyncedEpoch(const char* mac, uint32_t epoch) {
  if (!mac || mac[0] == '\0' || epoch == 0) return;
  if (!Storage.ensureDirectoryExists(kHistoryDir)) return;

  std::string existing;
  if (Storage.exists(kSyncStatePath)) {
    Storage.readFileToString("SBT", kSyncStatePath, 2048, existing);
  }

  std::string updated;
  bool replaced = false;
  size_t pos = 0;
  while (pos < existing.size()) {
    size_t nl = existing.find('\n', pos);
    if (nl == std::string::npos) nl = existing.size();
    std::string line = existing.substr(pos, nl - pos);
    pos = nl + 1;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    const size_t sp = line.find(' ');
    if (sp != std::string::npos && line.compare(0, sp, mac) == 0) {
      char buf[48];
      std::snprintf(buf, sizeof(buf), "%s %lu\n", mac, static_cast<unsigned long>(epoch));
      updated += buf;
      replaced = true;
    } else {
      updated += line;
      updated += '\n';
    }
  }
  if (!replaced) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%s %lu\n", mac, static_cast<unsigned long>(epoch));
    updated += buf;
  }

  Storage.writeFile(kSyncStatePath, String(updated.c_str()));
}

#if FREEINK_CAP_BLE_HID_HOST

struct NotifyInbox {
  SemaphoreHandle_t sem = nullptr;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  uint8_t data[32] = {};
  size_t len = 0;
};

NotifyInbox g_inbox{};

void onGattNotify(NimBLERemoteCharacteristic*, uint8_t* pData, size_t length, bool) {
  if (!pData || length == 0 || !g_inbox.sem) return;
  const size_t n = std::min(length, sizeof(g_inbox.data));
  taskENTER_CRITICAL(&g_inbox.mux);
  std::memcpy(g_inbox.data, pData, n);
  g_inbox.len = n;
  taskEXIT_CRITICAL(&g_inbox.mux);
  xSemaphoreGive(g_inbox.sem);
}

bool sendCommand(NimBLERemoteCharacteristic* chWrite, const uint8_t* payload, size_t len, bool writeResp,
                 uint8_t* outBuf, size_t outCap, size_t& outLen, uint32_t timeoutMs = 3000) {
  // Drain any stale signal before writing.
  xSemaphoreTake(g_inbox.sem, 0);
  if (!chWrite->writeValue(payload, len, writeResp)) {
    return false;
  }
  if (xSemaphoreTake(g_inbox.sem, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) {
    return false;
  }
  taskENTER_CRITICAL(&g_inbox.mux);
  const size_t n = std::min(g_inbox.len, outCap);
  std::memcpy(outBuf, g_inbox.data, n);
  outLen = n;
  taskEXIT_CRITICAL(&g_inbox.mux);
  return outLen > 0;
}

uint32_t readBE32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

uint16_t readBE16(const uint8_t* p) {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]));
}

bool decodePairSample(uint8_t dNib, uint8_t tByte, uint8_t hByte, float& outTempC, uint8_t& outHum) {
  const float mag = static_cast<float>(tByte & 0x7F) + static_cast<float>(dNib & 0x0F) * 0.1f;
  const float t = (tByte & 0x80) ? mag : -mag;
  const uint8_t h = hByte & 0x7F;
  if ((t == 0.0f && h == 0) || h > 100 || t < -40.0f || t > 85.0f) {
    return false;
  }
  outTempC = t;
  outHum = h;
  return true;
}

struct SlotJob {
  uint8_t slot = 0;
  bool is32BitCount = true;  // W3400010 uses 4-byte count/index; older Meter Plus uses 2-byte
  uint32_t oldest = 0;
  uint32_t newest = 0;
  uint32_t count = 0;
  uint16_t interval = 60;
  uint32_t startIdx = 0;
};

void formatCsvRow(char* line, size_t cap, uint32_t epoch, const char* mac, float tempC, uint8_t hum,
                  int8_t batteryPct, int8_t rssi) {
  char isoBuf[32] = "";
  if (epoch >= 1704067200u) {
    const time_t t = static_cast<time_t>(epoch);
    struct tm tmLocal {};
    localtime_r(&t, &tmLocal);
    std::snprintf(isoBuf, sizeof(isoBuf), "%04d-%02d-%02dT%02d:%02d:%02d", tmLocal.tm_year + 1900,
                  tmLocal.tm_mon + 1, tmLocal.tm_mday, tmLocal.tm_hour, tmLocal.tm_min, tmLocal.tm_sec);
  }
  const float tempF = tempC * 9.0f / 5.0f + 32.0f;
  char batBuf[8] = "";
  if (batteryPct >= 0 && batteryPct <= 100) {
    std::snprintf(batBuf, sizeof(batBuf), "%d", static_cast<int>(batteryPct));
  }
  std::snprintf(line, cap, "%s,%lu,%s,%.1f,%.1f,%u,%s,%d\n", isoBuf, static_cast<unsigned long>(epoch), mac, tempF,
                tempC, static_cast<unsigned>(hum), batBuf, static_cast<int>(rssi));
}

void syncTaskFn(void*) {
  const SyncParams params = g_params;
  uint32_t lastEpoch = loadLastSyncedEpoch(params.mac);
  setStatus(SyncPhase::Connecting, 0, 0, lastEpoch, "Connecting to sensor...");

  if (!g_inbox.sem) {
    g_inbox.sem = xSemaphoreCreateBinary();
  }

  // Pause passive scanning cleanly without tearing down NimBLE.
  switchbot::pauseScanForGatt();
  delay(80);

  NimBLEClient* client = nullptr;
  bool ok = false;
  uint32_t fetchedTotal = 0;
  uint32_t totalToFetch = 0;
  uint32_t newestWrittenEpoch = lastEpoch;
  char errMsg[48] = "";

  do {
    if (g_cancel.load() || !gpio.isUsbConnected()) break;

    if (!NimBLEDevice::isInitialized() && !NimBLEDevice::init("")) {
      std::strncpy(errMsg, "BLE init failed", sizeof(errMsg) - 1);
      break;
    }

    client = NimBLEDevice::createClient();
    if (!client) {
      std::strncpy(errMsg, "BLE client alloc failed", sizeof(errMsg) - 1);
      break;
    }
    client->setConnectTimeout(8000);

    // Connect using observed address type first, then fall back to the alternate type.
    NimBLEAddress primaryAddr(std::string(params.mac), params.addrType);
    bool connected = client->connect(primaryAddr, true);
    if (!connected && !g_cancel.load()) {
      const uint8_t altType = (params.addrType == BLE_ADDR_PUBLIC) ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
      NimBLEAddress altAddr(std::string(params.mac), altType);
      connected = client->connect(altAddr, true);
    }
    if (!connected) {
      std::strncpy(errMsg, "Sensor busy or out of range", sizeof(errMsg) - 1);
      break;
    }

    auto* svc = client->getService(kServiceUuid);
    if (!svc) {
      std::strncpy(errMsg, "SwitchBot GATT service missing", sizeof(errMsg) - 1);
      break;
    }
    auto* chWrite = svc->getCharacteristic(kWriteUuid);
    auto* chNotify = svc->getCharacteristic(kNotifyUuid);
    if (!chWrite || !chNotify) {
      std::strncpy(errMsg, "SwitchBot GATT chars missing", sizeof(errMsg) - 1);
      break;
    }
    if (!chNotify->subscribe(true, onGattNotify, true)) {
      std::strncpy(errMsg, "BLE notify subscribe failed", sizeof(errMsg) - 1);
      break;
    }

    // 1. Read-only: list recording slots (57 0f 3a).
    uint8_t resp[32] = {};
    size_t respLen = 0;
    const uint8_t cmd3a[3] = {0x57, 0x0F, 0x3A};
    if (!sendCommand(chWrite, cmd3a, sizeof(cmd3a), true, resp, sizeof(resp), respLen) || respLen < 3 ||
        resp[0] != 0x01) {
      std::strncpy(errMsg, "History slot query failed", sizeof(errMsg) - 1);
      break;
    }

    // Slots follow byte [1] (which is an opaque status/count byte), newest first.
    std::vector<uint8_t> slots;
    for (size_t i = 2; i < respLen; ++i) {
      slots.push_back(resp[i]);
    }
    if (slots.empty()) {
      slots.push_back(0);
    }

    // 2. Read-only: inspect each slot oldest-first (57 0f 3b <slot>).
    std::vector<SlotJob> jobs;
    for (auto it = slots.rbegin(); it != slots.rend(); ++it) {
      if (g_cancel.load() || !gpio.isUsbConnected()) break;
      const uint8_t slot = *it;
      const uint8_t cmd3b[4] = {0x57, 0x0F, 0x3B, slot};
      if (!sendCommand(chWrite, cmd3b, sizeof(cmd3b), true, resp, sizeof(resp), respLen) || resp[0] != 0x01) {
        continue;
      }

      SlotJob job{};
      job.slot = slot;
      if (respLen >= 15) {
        // W3400010 Outdoor Meter format: 01 <oldest:4> <newest:4> <count:4> <interval:2>
        job.is32BitCount = true;
        job.oldest = readBE32(&resp[1]);
        job.newest = readBE32(&resp[5]);
        job.count = readBE32(&resp[9]);
        job.interval = readBE16(&resp[13]);
      } else if (respLen >= 13) {
        // Legacy Meter / Meter Plus format: 01 <oldest:4> <newest:4> <count:2> <interval:2>
        job.is32BitCount = false;
        job.oldest = readBE32(&resp[1]);
        job.newest = readBE32(&resp[5]);
        job.count = readBE16(&resp[9]);
        job.interval = readBE16(&resp[11]);
      } else {
        continue;
      }

      if (job.count < 2 || job.interval == 0) continue;
      if (lastEpoch >= job.newest) continue;

      uint32_t startIdx = 0;
      if (lastEpoch >= job.oldest) {
        startIdx = (lastEpoch - job.oldest) / job.interval + 1;
      }
      startIdx &= ~1u;  // SwitchBot 3c requires even index (packed in pairs)
      if (startIdx + 2 > job.count) continue;

      job.startIdx = startIdx;
      totalToFetch += (job.count - startIdx);
      jobs.push_back(job);
      LOG_INF("SBT", "History slot %u: count=%lu interval=%us start=%lu", static_cast<unsigned>(slot),
              static_cast<unsigned long>(job.count), static_cast<unsigned>(job.interval),
              static_cast<unsigned long>(startIdx));
    }

    if (g_cancel.load() || !gpio.isUsbConnected()) break;

    if (jobs.empty() || totalToFetch == 0) {
      ok = true;
      setStatus(SyncPhase::UpToDate, 0, 0, lastEpoch, "History up to date");
      break;
    }

    if (!Storage.ensureDirectoryExists(kHistoryDir)) {
      std::strncpy(errMsg, "SD /thermometer mkdir failed", sizeof(errMsg) - 1);
      break;
    }

    const bool needHeader = !Storage.exists(kHistoryPath);
    HalFile file = Storage.open(kHistoryPath, O_WRONLY | O_CREAT | O_APPEND);
    if (!file) {
      std::strncpy(errMsg, "SD history.csv open failed", sizeof(errMsg) - 1);
      break;
    }
    if (needHeader || file.size() == 0) {
      file.println("timestamp_iso,epoch,mac,temp_f,temp_c,humidity_pct,battery_pct,rssi_dbm");
    }

    setStatus(SyncPhase::Syncing, 0, totalToFetch, lastEpoch, "Syncing sensor history...");

    std::string writeBuf;
    writeBuf.reserve(4096);
    uint32_t unsavedCount = 0;
    bool aborted = false;

    for (const auto& job : jobs) {
      if (g_cancel.load() || !gpio.isUsbConnected()) {
        aborted = true;
        break;
      }

      // Re-select slot with 57 0f 3b <slot> before issuing 57 0f 3c reads.
      const uint8_t sel3b[4] = {0x57, 0x0F, 0x3B, job.slot};
      if (!sendCommand(chWrite, sel3b, sizeof(sel3b), true, resp, sizeof(resp), respLen) || resp[0] != 0x01) {
        continue;
      }

      for (uint32_t idx = job.startIdx; idx < job.count;) {
        if (g_cancel.load() || !gpio.isUsbConnected()) {
          aborted = true;
          break;
        }

        const uint32_t remaining = job.count - idx;
        const uint8_t n = static_cast<uint8_t>(std::min<uint32_t>(6u, remaining) & ~1u);
        if (n < 2) break;

        uint8_t cmd3c[9];
        size_t cmdLen = 0;
        cmd3c[0] = 0x57;
        cmd3c[1] = 0x0F;
        cmd3c[2] = 0x3C;
        cmd3c[3] = job.slot;
        if (job.is32BitCount) {
          cmd3c[4] = static_cast<uint8_t>((idx >> 24) & 0xFF);
          cmd3c[5] = static_cast<uint8_t>((idx >> 16) & 0xFF);
          cmd3c[6] = static_cast<uint8_t>((idx >> 8) & 0xFF);
          cmd3c[7] = static_cast<uint8_t>(idx & 0xFF);
          cmd3c[8] = n;
          cmdLen = 9;
        } else {
          cmd3c[4] = static_cast<uint8_t>((idx >> 8) & 0xFF);
          cmd3c[5] = static_cast<uint8_t>(idx & 0xFF);
          cmd3c[6] = n;
          cmdLen = 7;
        }

        // Try write-without-response first (fastest), retry once with response on glitch.
        bool gotChunk = sendCommand(chWrite, cmd3c, cmdLen, false, resp, sizeof(resp), respLen, 2500);
        if (!gotChunk || resp[0] != 0x01) {
          gotChunk = sendCommand(chWrite, cmd3c, cmdLen, true, resp, sizeof(resp), respLen, 3000);
        }
        if (!gotChunk || resp[0] != 0x01) {
          LOG_ERR("SBT", "History chunk failed at slot=%u idx=%lu (len=%u status=0x%02x)",
                  static_cast<unsigned>(job.slot), static_cast<unsigned long>(idx), static_cast<unsigned>(respLen),
                  respLen ? resp[0] : 0);
          std::strncpy(errMsg, "BLE read interrupted", sizeof(errMsg) - 1);
          aborted = true;
          break;
        }

        const size_t payloadBytes = respLen - 1;
        uint32_t emitted = 0;
        for (size_t off = 0; off + 4 < payloadBytes && emitted < n; off += 5) {
          const uint8_t t1 = resp[1 + off];
          const uint8_t h1 = resp[1 + off + 1];
          const uint8_t d = resp[1 + off + 2];
          const uint8_t t2 = resp[1 + off + 3];
          const uint8_t h2 = resp[1 + off + 4];

          float tc = 0.0f;
          uint8_t hum = 0;
          const uint32_t ts1 = job.oldest + (idx + emitted) * job.interval;
          if (ts1 > newestWrittenEpoch && decodePairSample(d >> 4, t1, h1, tc, hum)) {
            char row[128];
            formatCsvRow(row, sizeof(row), ts1, params.mac, tc, hum, params.batteryPct, params.rssi);
            writeBuf += row;
            newestWrittenEpoch = ts1;
            ++fetchedTotal;
            ++unsavedCount;
          }
          ++emitted;

          if (emitted < n) {
            const uint32_t ts2 = job.oldest + (idx + emitted) * job.interval;
            if (ts2 > newestWrittenEpoch && decodePairSample(d & 0x0F, t2, h2, tc, hum)) {
              char row[128];
              formatCsvRow(row, sizeof(row), ts2, params.mac, tc, hum, params.batteryPct, params.rssi);
              writeBuf += row;
              newestWrittenEpoch = ts2;
              ++fetchedTotal;
              ++unsavedCount;
            }
            ++emitted;
          }
        }

        idx += n;

        // Flush to SD and checkpoint sync_state every 120 readings (~2 hours) so progress is crash/unplug-safe.
        if (unsavedCount >= 120 || writeBuf.size() >= 3500) {
          if (!writeBuf.empty()) {
            file.write(reinterpret_cast<const uint8_t*>(writeBuf.data()), writeBuf.size());
            file.flush();
            writeBuf.clear();
          }
          if (newestWrittenEpoch > lastEpoch) {
            saveLastSyncedEpoch(params.mac, newestWrittenEpoch);
            lastEpoch = newestWrittenEpoch;
          }
          unsavedCount = 0;
          setStatus(SyncPhase::Syncing, fetchedTotal, totalToFetch, newestWrittenEpoch, "Syncing sensor history...");
        }
      }
      if (aborted) break;
    }

    if (!writeBuf.empty()) {
      file.write(reinterpret_cast<const uint8_t*>(writeBuf.data()), writeBuf.size());
      file.flush();
      writeBuf.clear();
    }
    file.close();
    if (newestWrittenEpoch > lastEpoch) {
      saveLastSyncedEpoch(params.mac, newestWrittenEpoch);
    }

    if (!aborted) {
      ok = true;
      char doneMsg[48];
      std::snprintf(doneMsg, sizeof(doneMsg), "Synced +%lu readings", static_cast<unsigned long>(fetchedTotal));
      setStatus(SyncPhase::Done, fetchedTotal, totalToFetch, newestWrittenEpoch, doneMsg);
      LOG_INF("SBT", "SwitchBot onboard history sync complete: +%lu readings (up to %lu)",
              static_cast<unsigned long>(fetchedTotal), static_cast<unsigned long>(newestWrittenEpoch));
    }
  } while (false);

  if (client) {
    if (client->isConnected()) {
      client->disconnect();
      const uint32_t t0 = millis();
      while (client->isConnected() && millis() - t0 < 1500) {
        delay(20);
      }
    }
    NimBLEDevice::deleteClient(client);
    client = nullptr;
  }

  if (!ok && !g_cancel.load()) {
    if (!gpio.isUsbConnected()) {
      setStatus(SyncPhase::Idle, fetchedTotal, totalToFetch, newestWrittenEpoch, "Sync paused (USB unplugged)");
    } else {
      setStatus(SyncPhase::Error, fetchedTotal, totalToFetch, newestWrittenEpoch,
                errMsg[0] ? errMsg : "History sync failed");
    }
  }

  // Resume passive live BLE scanning if we weren't cancelled by exiting ThermometerActivity.
  if (!g_cancel.load()) {
    switchbot::resumeScanAfterGatt();
  }

  g_taskHandle = nullptr;
  g_running.store(false);
  vTaskDelete(nullptr);
}

#endif  // FREEINK_CAP_BLE_HID_HOST

}  // namespace

bool startSync(const char* mac, uint8_t addrType, int8_t batteryPct, int8_t rssi) {
#if FREEINK_CAP_BLE_HID_HOST
  if (!mac || mac[0] == '\0') return false;
  if (g_running.exchange(true)) return false;

  g_cancel.store(false);
  std::strncpy(g_params.mac, mac, sizeof(g_params.mac) - 1);
  g_params.mac[sizeof(g_params.mac) - 1] = '\0';
  g_params.addrType = addrType;
  g_params.batteryPct = batteryPct;
  g_params.rssi = rssi;

  BaseType_t res = xTaskCreatePinnedToCore(syncTaskFn, "SwitchBotSync", 8192, nullptr, 1, &g_taskHandle, 0);
  if (res != pdPASS) {
    g_taskHandle = nullptr;
    g_running.store(false);
    setStatus(SyncPhase::Error, 0, 0, 0, "Sync task start failed");
    return false;
  }
  return true;
#else
  (void)mac;
  (void)addrType;
  (void)batteryPct;
  (void)rssi;
  return false;
#endif
}

void cancelSync(bool waitForStop) {
  g_cancel.store(true);
  if (waitForStop) {
    const uint32_t t0 = millis();
    while (g_running.load() && millis() - t0 < 5000) {
      delay(20);
    }
  }
}

bool isSyncing() { return g_running.load(); }

SyncStatus getSyncStatus() {
  SyncStatus out{};
  taskENTER_CRITICAL(&g_statusMux);
  out = g_status;
  taskEXIT_CRITICAL(&g_statusMux);
  return out;
}

void resetStatus() {
  if (!g_running.load()) {
    g_params.mac[0] = '\0';
    setStatus(SyncPhase::Idle, 0, 0, 0, "");
  }
}

namespace {
bool parseCsvTempRow(const char* line, int64_t& outEpoch, char* outMac, size_t outMacCap, float& outTempC) {
  // Format: timestamp_iso,epoch,mac,temp_f,temp_c,humidity_pct,battery_pct,rssi_dbm
  const char* c1 = std::strchr(line, ',');
  if (!c1) return false;
  const char* c2 = std::strchr(c1 + 1, ',');
  if (!c2) return false;
  const char* c3 = std::strchr(c2 + 1, ',');
  if (!c3) return false;
  const char* c4 = std::strchr(c3 + 1, ',');
  if (!c4) return false;

  char* endEpoch = nullptr;
  const long long ep = std::strtoll(c1 + 1, &endEpoch, 10);
  if (endEpoch == c1 + 1 || ep < 1704067200LL) return false;

  const size_t macLen = static_cast<size_t>(c3 - (c2 + 1));
  if (macLen == 0 || macLen >= outMacCap) return false;
  std::memcpy(outMac, c2 + 1, macLen);
  outMac[macLen] = '\0';

  char* endTemp = nullptr;
  const float tc = std::strtof(c4 + 1, &endTemp);
  if (endTemp == c4 + 1 || tc < -50.0f || tc > 100.0f) return false;

  outEpoch = static_cast<int64_t>(ep);
  outTempC = tc;
  return true;
}
}  // namespace

int loadRecentHistory12hPair(const char* mac0, const char* mac1, int64_t nowEpoch) {
  const bool want0 = (mac0 != nullptr && mac0[0] != '\0');
  const bool want1 = (mac1 != nullptr && mac1[0] != '\0');
  if (!want0 && !want1) return 0;
  if (!Storage.exists(kHistoryPath)) return 0;

  HalFile file = Storage.open(kHistoryPath, O_RDONLY);
  if (!file) return 0;

  // 256 KB easily covers >24h of dual-sensor 1-min rows (~55 bytes/row).
  constexpr uint64_t kMaxTailBytes = 256ULL * 1024ULL;
  const uint64_t fileSize = file.size();
  const uint64_t startPos = (fileSize > kMaxTailBytes) ? (fileSize - kMaxTailBytes) : 0;
  if (startPos > 0) {
    file.seek64(startPos);
  }

  const int64_t cutoffEpoch = (nowEpoch >= 1704067200) ? (nowEpoch - 12LL * 3600LL) : 1704067200LL;
  const int64_t maxEpoch = (nowEpoch >= 1704067200) ? (nowEpoch + 300LL) : INT64_MAX;

  char readBuf[1024];
  char lineBuf[192];
  size_t lineLen = 0;
  bool skipFirstPartial = (startPos > 0);
  int merged0 = 0;
  int merged1 = 0;

  auto processLine = [&]() {
    lineBuf[lineLen] = '\0';
    if (lineLen > 0) {
      int64_t ep = 0;
      char rowMac[24] = "";
      float tc = 0.0f;
      if (parseCsvTempRow(lineBuf, ep, rowMac, sizeof(rowMac), tc)) {
        if (ep >= cutoffEpoch && ep <= maxEpoch) {
          if (want0 && std::strcmp(rowMac, mac0) == 0) {
            switchbot::recordTempHistorySample(0, mac0, ep, tc);
            ++merged0;
          } else if (want1 && std::strcmp(rowMac, mac1) == 0) {
            switchbot::recordTempHistorySample(1, mac1, ep, tc);
            ++merged1;
          }
        }
      }
    }
    lineLen = 0;
  };

  while (true) {
    const int n = file.read(readBuf, sizeof(readBuf));
    if (n <= 0) break;
    for (int i = 0; i < n; ++i) {
      const char ch = readBuf[i];
      if (ch == '\n') {
        if (skipFirstPartial) {
          skipFirstPartial = false;
          lineLen = 0;
        } else {
          processLine();
        }
      } else if (ch != '\r' && !skipFirstPartial) {
        if (lineLen + 1 < sizeof(lineBuf)) {
          lineBuf[lineLen++] = ch;
        }
      }
    }
  }
  if (!skipFirstPartial && lineLen > 0) {
    processLine();
  }

  file.close();
  LOG_INF("SBT", "Loaded 12h CSV samples: in=%d (%s) out=%d (%s)", merged0, want0 ? mac0 : "-", merged1,
          want1 ? mac1 : "-");
  return merged0 + merged1;
}

}  // namespace switchbot_history
