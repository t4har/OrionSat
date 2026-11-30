// Black-box record format (stored in flash by src/blackbox_fs.cpp).
//
//   record = 0xA5 | type | len | payload[len] | crc8(type, len, payload)
//
// A record cut short by a power loss, or damaged in flash, fails its CRC; the decoder
// skips ahead to the next 0xA5 and carries on, so one bad record never hides the rest.
// Values are stored little-endian (ESP32 and PCs are both little-endian).
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "mission.h"
#include "telemetry.h"

namespace ecube {

constexpr uint8_t BB_MAGIC = 0xA5;
constexpr size_t BB_MAX_TEXT = 40;
constexpr size_t BB_MAX_RECORD = 3 + 64 + 1;

enum class BbType : uint8_t { Boot = 1, Sample = 2, Event = 3 };

enum class LogEvent : uint8_t {
  Mission = 1,      // arg = MissionEvent, text = details (deploy reason, ...)
  I2cRecovery = 2,  // arg = recovery count
  Sensors = 3,      // text = sensor list after (re-)detection
  SafeMode = 4,     // arg = crash streak
  Command = 5,      // text = the command line received
  Note = 6,
};
const char* logEventName(LogEvent e);

struct BbBoot {
  uint32_t tMs, bootCount, buildId;
  uint8_t resetKind, safeMode, crashStreak;
};
struct BbEvent {
  uint32_t tMs;
  uint8_t code;  // LogEvent
  uint8_t state; // MissionState at the time
  int32_t arg;
  char text[BB_MAX_TEXT + 1];
};

struct BbRecord {
  BbType type;
  BbBoot boot;
  Sample sample;
  BbEvent event;
};

uint8_t crc8(const uint8_t* p, size_t n);

// Encoders return the record length written to out (out must hold BB_MAX_RECORD bytes).
size_t bbEncodeBoot(const BbBoot& b, uint8_t* out);
size_t bbEncodeSample(const Sample& s, uint8_t* out);
size_t bbEncodeEvent(uint32_t tMs, LogEvent code, MissionState st, int32_t arg, const char* text, uint8_t* out);

// Decodes the next valid record at or after *pos. Returns false at the end of the data.
// Bytes skipped because of corruption are added to *skipped.
bool bbNext(const uint8_t* buf, size_t len, size_t* pos, BbRecord* rec, uint32_t* skipped);

// One CSV line per record (no newline):
//   S,<t_ms,ax,...,hum,state>     sample (same columns as the live stream)
//   E,<t_ms>,<event>,<state>,<arg>,<text>
//   B,<t_ms>,<boot>,<reset>,<safe_mode>,<crash_streak>,<build_id>
int bbFormat(const BbRecord& r, char* out, size_t n);

// How often to store a sample in each mission state (0 = every sample, 100 Hz).
uint16_t bbSampleIntervalMs(MissionState s);

}  // namespace ecube
