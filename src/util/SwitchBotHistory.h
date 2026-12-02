#pragma once

#include <cstddef>
#include <cstdint>

#include "SwitchBotSensor.h"

namespace switchbot_history {

constexpr const char* kHistoryDir = "/thermometer";
constexpr const char* kHistoryPath = "/thermometer/history.csv";

// Append a reading into ESP32 RTC SLOW RAM (zero SD I/O, survives deep sleep).
// Returns true if queued (or false if reading is invalid).
bool record(const SwitchBotReading& reading);

// Number of readings currently buffered in RTC RAM waiting to be written to SD.
uint16_t pendingCount();

// True when the RTC RAM buffer reached its sleep-flush threshold (60 samples = 2 hours at 2m cadence).
bool shouldFlushInSleep();

// Flush all buffered RTC RAM readings to /thermometer/history.csv on the mounted SD card.
// Safe to call when buffer is empty (no-op, zero SD I/O). Returns true on success or empty buffer.
bool flushToSd();

}  // namespace switchbot_history
