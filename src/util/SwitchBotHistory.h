#pragma once

#include <cstdint>

namespace switchbot_history {

constexpr const char* kHistoryDir = "/thermometer";
constexpr const char* kHistoryPath = "/thermometer/history.csv";
constexpr const char* kSyncStatePath = "/thermometer/sync_state.txt";

enum class SyncPhase : uint8_t {
  Idle = 0,
  Connecting,
  Syncing,
  UpToDate,
  Done,
  Error,
};

struct SyncStatus {
  SyncPhase phase = SyncPhase::Idle;
  uint32_t fetchedCount = 0;
  uint32_t totalCount = 0;
  uint32_t lastSyncedEpoch = 0;
  char detail[48] = "";
};

// Starts an asynchronous, read-only BLE GATT onboard-history sync from a SwitchBot
// meter (W3400010 / Meter / Meter Plus) into /thermometer/history.csv.
// Intended to run while in Thermometer mode AND charging on USB power.
bool startSync(const char* mac, uint8_t addrType, int8_t batteryPct = -1, int8_t rssi = 0);

// Requests immediate cancellation and optionally waits for the sync task to exit cleanly.
void cancelSync(bool waitForStop = true);

// True while the background GATT sync task is active.
bool isSyncing();

// Thread-safe snapshot of current sync phase and progress.
SyncStatus getSyncStatus();

// Reset displayed terminal status (e.g. when switching sensors or leaving screen).
void resetStatus();

// Fast tail-read of /thermometer/history.csv to backfill the last 12 hours for `mac`
// into the RTC sparkline buffer (safe to call only when SD card is mounted).
// Returns number of CSV rows merged.
int loadRecentHistory12h(const char* mac, int64_t nowEpoch);

}  // namespace switchbot_history
