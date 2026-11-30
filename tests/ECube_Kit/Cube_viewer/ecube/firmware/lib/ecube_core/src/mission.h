// Parachute recovery state machine for drop tests (drone / building), servo release.
//
//   SAFE ──ARM──▶ ARMED ──lifted ≥ liftMinM──▶ LIFTED ──free fall / baro drop──▶ DEPLOYED ──still 3 s──▶ LANDED
//     ▲  ◀─DISARM─┘ ▲ ◀──back below liftMinM - 2 m──┘                                                    │
//     └──────────────────────────────── LOCK (servo re-latched, chute repacked) ◀────────────────────────┘
//
// Primary trigger: free fall (accelerometer magnitude < freefallMaxG for freefallMinMs).
// Backup trigger : barometer shows a drop of baroDropM within baroDropWindowMs.
// Without a barometer the lift condition cannot be checked: free fall then triggers
// directly from ARMED (the arm() result says so).
//
// Pure logic (no Arduino): main.cpp feeds it samples and moves the servo.
#pragma once
#include <stdint.h>

namespace ecube {

enum class MissionState : uint8_t { Safe = 0, Armed = 1, Lifted = 2, Deployed = 3, Landed = 4 };
enum class DeployReason : uint8_t { None = 0, Freefall, BaroDrop, Manual, ResumeAfterReset };
enum class MissionEvent : uint8_t { None = 0, Armed, Disarmed, Lifted, LiftLost, Deploy, Landed, Locked };

const char* missionStateName(MissionState s);
const char* deployReasonName(DeployReason r);
const char* missionEventName(MissionEvent e);

struct MissionConfig {
  float liftMinM = 5.0f;           // height above the arming point before a drop counts
  float liftHysteresisM = 2.0f;    // LIFTED -> ARMED again below liftMinM - this
  float freefallMaxG = 0.35f;      // |a| below this = falling (1 g at rest, ~0 g in free fall)
  uint16_t freefallMinMs = 100;    // ...for at least this long (rejects bumps)
  float baroDropM = 5.0f;          // backup: fell this much...
  uint16_t baroDropWindowMs = 1000;  // ...within this time (a drone descends at ~2-3 m/s)
  float landedAccTolG = 0.12f;     // |a| within 1 g +- this...
  float landedGyroMaxDps = 8.0f;   // ...and rotation below this...
  uint16_t landedMinMs = 3000;     // ...for this long = on the ground
  uint16_t landedEarliestMs = 2000;  // never "landed" sooner than this after deploy
};

struct MissionInput {
  uint32_t nowMs;
  float accG;      // |a| in g, NaN if no accelerometer reading
  float gyroDps;   // |w| in deg/s, NaN if no gyro
  float altM;      // altitude relative to the boot reference, NaN if no barometer
  bool baroFresh;  // altM is a new barometer sample this tick
};

enum class ArmResult : uint8_t { Ok = 0, OkNoBaro, NotSafe, NoAccelerometer };
const char* armResultText(ArmResult r);

class Mission {
 public:
  explicit Mission(const MissionConfig& cfg = MissionConfig());

  // Commands. Each returns the event it caused (None if refused / no change).
  ArmResult arm(uint32_t nowMs, bool hasImu, bool hasBaro, float altM);
  MissionEvent disarm();                  // ARMED/LIFTED -> SAFE (refused once deployed)
  MissionEvent manualDeploy(uint32_t nowMs);  // any state (bench test of the servo)
  MissionEvent lock();                    // DEPLOYED/LANDED/SAFE -> SAFE, servo back to latched

  // After an unexpected reset: continue from the saved state. LIFTED becomes DEPLOYED
  // immediately (fail-safe: an open chute is safe, a missed deployment is not).
  MissionEvent resume(MissionState saved, uint32_t nowMs, bool hasBaro, float armAltM);

  MissionEvent update(const MissionInput& in);

  MissionState state() const { return state_; }
  bool deployCommanded() const { return state_ == MissionState::Deployed || state_ == MissionState::Landed; }
  DeployReason reason() const { return reason_; }
  float armAltM() const { return armAlt_; }
  float maxHeightM() const { return maxHeight_; }  // above the arming point
  bool liftCheck() const { return liftCheck_; }

 private:
  void deploy(uint32_t now, DeployReason r);
  void clearHistory();

  MissionConfig cfg_;
  MissionState state_ = MissionState::Safe;
  DeployReason reason_ = DeployReason::None;
  bool liftCheck_ = true;
  float armAlt_ = 0.0f;
  float maxHeight_ = 0.0f;
  uint32_t ffStart_ = 0;
  bool ffActive_ = false;
  uint32_t deployMs_ = 0;
  uint32_t stillStart_ = 0;
  bool stillActive_ = false;
  // barometer history for the backup trigger (5 Hz -> 16 samples = 3 s)
  static const int HIST = 16;
  float histAlt_[HIST];
  uint32_t histT_[HIST];
  int histN_ = 0, histHead_ = 0;
};

}  // namespace ecube
