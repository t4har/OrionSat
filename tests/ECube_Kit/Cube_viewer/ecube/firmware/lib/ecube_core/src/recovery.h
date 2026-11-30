// Fault recovery: what survives a reset, what to do at boot, when to unstick the I2C
// bus, plus small helpers for the servo and the landing beacon. Pure logic.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "mission.h"

namespace ecube {

enum class ResetKind : uint8_t { PowerOn = 0, Software, Crash, Brownout, External, Other };
const char* resetKindName(ResetKind k);

// Kept in RTC memory that is NOT cleared by watchdog / panic / software resets
// (it is lost on power-off). Checked with a CRC and the firmware build id, so stale
// or random contents (first power-on, new firmware flashed) are never trusted.
struct Persist {
  uint32_t magic;
  uint32_t buildId;
  uint32_t bootCount;      // boots since power-on
  uint8_t crashStreak;     // consecutive crash/brownout resets
  uint8_t missionState;    // MissionState
  uint8_t pad[2];
  float p0Pa;              // barometer reference (so altitudes stay comparable)
  float armAltM;           // altitude at arming, relative to p0Pa
  float gyroBias[3];       // so a resumed flight can skip the 2 s gyro calibration
  uint32_t crc;
};

constexpr uint32_t PERSIST_MAGIC = 0xEC0BE5A1u;
constexpr uint8_t SAFE_MODE_CRASHES = 3;
constexpr uint32_t STABLE_AFTER_MS = 60000;  // crash streak cleared after this long without a crash

uint32_t crc32(const void* data, size_t n, uint32_t crc = 0);
void persistSeal(Persist& p);                       // fills magic + crc
bool persistValid(const Persist& p, uint32_t buildId);

struct BootPlan {
  bool fresh;              // persist was invalid / power-on: start from scratch
  bool safeMode;           // too many crashes in a row: run without optional subsystems
  bool resumeMission;      // re-enter the saved mission state
  MissionState resumeState;
  bool skipGyroCal;        // in the air or armed: use the saved gyro bias
};

// Updates p (boot count, crash streak) and decides how to start.
BootPlan planBoot(Persist& p, ResetKind kind, uint32_t buildId);

// --------------------------------------------------------------- I2C bus health
// Counts consecutive failed transfers. fail() returns true when a bus recovery
// (9 SCL pulses + STOP + re-init) should run now; recoveries are rate limited.
class BusHealth {
 public:
  explicit BusHealth(uint16_t failThreshold = 10, uint32_t minIntervalMs = 1000)
      : threshold_(failThreshold), minInterval_(minIntervalMs) {}
  void ok() { streak_ = 0; }
  bool fail(uint32_t nowMs);
  void recovered(uint32_t nowMs);
  uint32_t recoveries() const { return recoveries_; }
  uint32_t failures() const { return failures_; }

 private:
  uint16_t threshold_;
  uint32_t minInterval_;
  uint16_t streak_ = 0;
  uint32_t failures_ = 0;
  uint32_t recoveries_ = 0;
  uint32_t last_ = 0;
  bool any_ = false;
};

// --------------------------------------------------------------- actuators
// LEDC duty for a servo pulse of `us` microseconds at `hz` with `bits` resolution.
uint32_t servoDuty(uint16_t us, uint8_t bits = 14, uint16_t hz = 50);
// Landing beacon pattern: 3 short beeps every 2 s. True = buzzer on.
bool beaconOn(uint32_t msSinceLanded);

}  // namespace ecube
