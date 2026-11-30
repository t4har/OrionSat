#include "mission.h"

#include <math.h>

namespace ecube {

const char* missionStateName(MissionState s) {
  switch (s) {
    case MissionState::Safe: return "SAFE";
    case MissionState::Armed: return "ARMED";
    case MissionState::Lifted: return "LIFTED";
    case MissionState::Deployed: return "DEPLOYED";
    case MissionState::Landed: return "LANDED";
  }
  return "?";
}

const char* deployReasonName(DeployReason r) {
  switch (r) {
    case DeployReason::None: return "none";
    case DeployReason::Freefall: return "freefall";
    case DeployReason::BaroDrop: return "baro-drop";
    case DeployReason::Manual: return "manual";
    case DeployReason::ResumeAfterReset: return "reset-in-flight";
  }
  return "?";
}

const char* missionEventName(MissionEvent e) {
  switch (e) {
    case MissionEvent::None: return "none";
    case MissionEvent::Armed: return "ARMED";
    case MissionEvent::Disarmed: return "DISARMED";
    case MissionEvent::Lifted: return "LIFTED";
    case MissionEvent::LiftLost: return "LIFT-LOST";
    case MissionEvent::Deploy: return "DEPLOY";
    case MissionEvent::Landed: return "LANDED";
    case MissionEvent::Locked: return "LOCKED";
  }
  return "?";
}

const char* armResultText(ArmResult r) {
  switch (r) {
    case ArmResult::Ok: return "armed";
    case ArmResult::OkNoBaro: return "armed WITHOUT barometer: any free fall deploys (no lift check)";
    case ArmResult::NotSafe: return "refused: not in SAFE (send LOCK after a deployment)";
    case ArmResult::NoAccelerometer: return "refused: no accelerometer, free fall cannot be detected";
  }
  return "?";
}

Mission::Mission(const MissionConfig& cfg) : cfg_(cfg) { clearHistory(); }

void Mission::clearHistory() {
  histN_ = histHead_ = 0;
  ffActive_ = stillActive_ = false;
}

ArmResult Mission::arm(uint32_t, bool hasImu, bool hasBaro, float altM) {
  if (state_ != MissionState::Safe) return ArmResult::NotSafe;
  if (!hasImu) return ArmResult::NoAccelerometer;
  liftCheck_ = hasBaro && !isnan(altM);
  armAlt_ = liftCheck_ ? altM : 0.0f;
  maxHeight_ = 0.0f;
  reason_ = DeployReason::None;
  clearHistory();
  state_ = MissionState::Armed;
  return liftCheck_ ? ArmResult::Ok : ArmResult::OkNoBaro;
}

MissionEvent Mission::disarm() {
  if (state_ != MissionState::Armed && state_ != MissionState::Lifted) return MissionEvent::None;
  state_ = MissionState::Safe;
  return MissionEvent::Disarmed;
}

MissionEvent Mission::manualDeploy(uint32_t now) {
  if (deployCommanded()) return MissionEvent::None;
  deploy(now, DeployReason::Manual);
  return MissionEvent::Deploy;
}

MissionEvent Mission::lock() {
  if (state_ == MissionState::Armed || state_ == MissionState::Lifted) return MissionEvent::None;
  state_ = MissionState::Safe;
  reason_ = DeployReason::None;
  return MissionEvent::Locked;
}

MissionEvent Mission::resume(MissionState saved, uint32_t now, bool hasBaro, float armAltM) {
  liftCheck_ = hasBaro;
  armAlt_ = armAltM;
  clearHistory();
  switch (saved) {
    case MissionState::Armed:
      state_ = MissionState::Armed;
      return MissionEvent::Armed;
    case MissionState::Lifted:
    case MissionState::Deployed:
      deploy(now, DeployReason::ResumeAfterReset);
      return MissionEvent::Deploy;
    case MissionState::Landed:
      state_ = MissionState::Landed;
      reason_ = DeployReason::ResumeAfterReset;
      return MissionEvent::None;
    default:
      state_ = MissionState::Safe;
      return MissionEvent::None;
  }
}

void Mission::deploy(uint32_t now, DeployReason r) {
  state_ = MissionState::Deployed;
  reason_ = r;
  deployMs_ = now;
  stillActive_ = false;
}

MissionEvent Mission::update(const MissionInput& in) {
  const uint32_t now = in.nowMs;
  const bool haveAlt = liftCheck_ && !isnan(in.altM);
  const float h = haveAlt ? in.altM - armAlt_ : NAN;

  if (haveAlt && in.baroFresh && (state_ == MissionState::Armed || state_ == MissionState::Lifted)) {
    histAlt_[histHead_] = in.altM;
    histT_[histHead_] = now;
    histHead_ = (histHead_ + 1) % HIST;
    if (histN_ < HIST) histN_++;
    if (h > maxHeight_) maxHeight_ = h;
  }

  // free-fall timer (shared by ARMED-without-lift-check and LIFTED)
  bool falling = !isnan(in.accG) && in.accG < cfg_.freefallMaxG;
  if (falling) {
    if (!ffActive_) {
      ffActive_ = true;
      ffStart_ = now;
    }
  } else {
    ffActive_ = false;
  }
  bool freefall = ffActive_ && (now - ffStart_) >= cfg_.freefallMinMs;

  switch (state_) {
    case MissionState::Safe:
      return MissionEvent::None;

    case MissionState::Armed:
      if (!liftCheck_) {
        if (freefall) {
          deploy(now, DeployReason::Freefall);
          return MissionEvent::Deploy;
        }
        return MissionEvent::None;
      }
      if (haveAlt && h >= cfg_.liftMinM) {
        state_ = MissionState::Lifted;
        return MissionEvent::Lifted;
      }
      return MissionEvent::None;

    case MissionState::Lifted: {
      if (freefall) {
        deploy(now, DeployReason::Freefall);
        return MissionEvent::Deploy;
      }
      if (haveAlt && in.baroFresh) {
        // backup: highest altitude within the window vs now
        for (int i = 0; i < histN_; i++) {
          if (now - histT_[i] <= cfg_.baroDropWindowMs && histAlt_[i] - in.altM >= cfg_.baroDropM) {
            deploy(now, DeployReason::BaroDrop);
            return MissionEvent::Deploy;
          }
        }
        if (h < cfg_.liftMinM - cfg_.liftHysteresisM) {  // brought back down without a drop
          state_ = MissionState::Armed;
          return MissionEvent::LiftLost;
        }
      }
      return MissionEvent::None;
    }

    case MissionState::Deployed: {
      bool still = !isnan(in.accG) && fabsf(in.accG - 1.0f) <= cfg_.landedAccTolG &&
                   (isnan(in.gyroDps) || in.gyroDps <= cfg_.landedGyroMaxDps);
      if (!still || now - deployMs_ < cfg_.landedEarliestMs) {
        stillActive_ = false;
        return MissionEvent::None;
      }
      if (!stillActive_) {
        stillActive_ = true;
        stillStart_ = now;
      }
      if (now - stillStart_ >= cfg_.landedMinMs) {
        state_ = MissionState::Landed;
        return MissionEvent::Landed;
      }
      return MissionEvent::None;
    }

    case MissionState::Landed:
      return MissionEvent::None;
  }
  return MissionEvent::None;
}

}  // namespace ecube
