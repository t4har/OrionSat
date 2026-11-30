#include "recovery.h"

#include <string.h>

namespace ecube {

const char* resetKindName(ResetKind k) {
  switch (k) {
    case ResetKind::PowerOn: return "power-on";
    case ResetKind::Software: return "software";
    case ResetKind::Crash: return "crash/watchdog";
    case ResetKind::Brownout: return "brownout";
    case ResetKind::External: return "reset-button";
    case ResetKind::Other: return "other";
  }
  return "?";
}

uint32_t crc32(const void* data, size_t n, uint32_t crc) {
  const uint8_t* p = (const uint8_t*)data;
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

void persistSeal(Persist& p) {
  p.magic = PERSIST_MAGIC;
  p.crc = crc32(&p, offsetof(Persist, crc));
}

bool persistValid(const Persist& p, uint32_t buildId) {
  return p.magic == PERSIST_MAGIC && p.buildId == buildId && p.crc == crc32(&p, offsetof(Persist, crc)) &&
         p.missionState <= (uint8_t)MissionState::Landed;
}

BootPlan planBoot(Persist& p, ResetKind kind, uint32_t buildId) {
  BootPlan plan{};
  // Power-on and the reset button are deliberate fresh starts. Anything else keeps
  // the saved state if it is intact and was written by this exact firmware.
  bool keep = kind != ResetKind::PowerOn && kind != ResetKind::External && persistValid(p, buildId);
  if (!keep) {
    memset(&p, 0, sizeof p);
    p.buildId = buildId;
    p.bootCount = 1;
    plan.fresh = true;
    plan.resumeState = MissionState::Safe;
    persistSeal(p);
    return plan;
  }
  p.bootCount++;
  if (kind == ResetKind::Crash || kind == ResetKind::Brownout) {
    if (p.crashStreak < 255) p.crashStreak++;
  } else {
    p.crashStreak = 0;  // a deliberate software restart (REBOOT command) clears the streak
  }
  plan.safeMode = p.crashStreak >= SAFE_MODE_CRASHES;
  plan.resumeState = (MissionState)p.missionState;
  plan.resumeMission = plan.resumeState != MissionState::Safe;
  plan.skipGyroCal = plan.resumeState == MissionState::Armed || plan.resumeState == MissionState::Lifted ||
                     plan.resumeState == MissionState::Deployed;
  persistSeal(p);
  return plan;
}

bool BusHealth::fail(uint32_t now) {
  failures_++;
  if (streak_ < 0xFFFF) streak_++;
  if (streak_ < threshold_) return false;
  if (any_ && now - last_ < minInterval_) return false;
  return true;
}

void BusHealth::recovered(uint32_t now) {
  recoveries_++;
  streak_ = 0;
  last_ = now;
  any_ = true;
}

uint32_t servoDuty(uint16_t us, uint8_t bits, uint16_t hz) {
  uint32_t period = 1000000u / hz;
  if (us > period) us = (uint16_t)period;
  return (uint32_t)(((uint64_t)us * ((1u << bits) - 1u) + period / 2) / period);
}

bool beaconOn(uint32_t ms) {
  uint32_t t = ms % 2000;
  return t < 900 && (t % 300) < 150;  // on 0-150, 300-450, 600-750
}

}  // namespace ecube
