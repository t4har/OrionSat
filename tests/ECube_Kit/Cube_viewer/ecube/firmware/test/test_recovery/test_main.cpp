// Host tests for the recovery system: parachute state machine, reset recovery,
// I2C bus health, black-box records, serial commands.   Run:  pio test -e native
#include <math.h>
#include <string.h>
#include <unity.h>

#include <string>
#include <vector>

#include "blackbox.h"
#include "command.h"
#include "mission.h"
#include "recovery.h"

using namespace ecube;

void setUp() {}
void tearDown() {}

// ------------------------------------------------------------------ flight simulator
// 100 Hz loop; barometer every 200 ms with +-0.3 m deterministic noise.
struct Sim {
  Mission m;
  uint32_t t = 0;
  float alt = 0;          // true altitude above the boot point
  bool baro = true;
  bool imu = true;
  std::vector<std::pair<uint32_t, MissionEvent>> events;

  float noise() const { return 0.3f * sinf(t * 0.37f); }

  // run for ms with the given |a|, |w| and vertical speed (m/s)
  void run(uint32_t ms, float accG, float gyroDps, float vz) {
    for (uint32_t k = 0; k < ms; k += 10) {
      t += 10;
      alt += vz * 0.01f;
      bool fresh = baro && t % 200 == 0;
      MissionInput in{t, imu ? accG : NAN, imu ? gyroDps : NAN, baro ? alt + noise() : NAN, fresh};
      MissionEvent e = m.update(in);
      if (e != MissionEvent::None) events.push_back({t, e});
    }
  }
  // free fall: speed builds up, |a| stays near 0
  void fall(uint32_t ms) {
    float v = 0;
    for (uint32_t k = 0; k < ms; k += 10) {
      v -= 9.81f * 0.01f;
      t += 10;
      alt += v * 0.01f;
      bool fresh = baro && t % 200 == 0;
      MissionInput in{t, imu ? 0.05f : NAN, imu ? 40.0f : NAN, baro ? alt + noise() : NAN, fresh};
      MissionEvent e = m.update(in);
      if (e != MissionEvent::None) events.push_back({t, e});
      if (m.state() == MissionState::Deployed) return;
    }
  }
  ArmResult arm() { return m.arm(t, imu, baro, baro ? alt + noise() : NAN); }
  // drone climbs to `h` at 2 m/s, hovers with the cube swinging
  void liftTo(float h) {
    run((uint32_t)(h / 2.0f * 1000), 1.0f, 3.0f, 2.0f);
    run(3000, 1.05f, 10.0f, 0.0f);
  }
};

void test_drop_deploys_on_freefall_within_120ms() {
  Sim s;
  s.run(2000, 1.0f, 0.5f, 0);
  TEST_ASSERT_EQUAL((int)ArmResult::Ok, (int)s.arm());
  s.run(2000, 1.0f, 0.5f, 0);
  TEST_ASSERT_EQUAL((int)MissionState::Armed, (int)s.m.state());
  s.liftTo(30);
  TEST_ASSERT_EQUAL((int)MissionState::Lifted, (int)s.m.state());
  uint32_t release = s.t;
  s.fall(3000);
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)s.m.state());
  TEST_ASSERT_EQUAL((int)DeployReason::Freefall, (int)s.m.reason());
  TEST_ASSERT_TRUE(s.events.back().first - release <= 120);
  TEST_ASSERT_TRUE(s.m.maxHeightM() > 27 && s.m.maxHeightM() < 33);

  // descent under canopy (swinging), then on the ground
  s.run(8000, 1.1f, 30.0f, -5.0f);
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)s.m.state());
  s.run(3500, 1.0f, 1.0f, 0.0f);
  TEST_ASSERT_EQUAL((int)MissionState::Landed, (int)s.m.state());
}

void test_no_deploy_on_bench_before_lift() {
  Sim s;
  s.arm();
  s.run(300, 0.1f, 50.0f, 0);  // tossed / dropped on the table
  TEST_ASSERT_EQUAL((int)MissionState::Armed, (int)s.m.state());
}

void test_short_low_g_in_flight_is_ignored() {
  Sim s;
  s.arm();
  s.liftTo(20);
  s.run(60, 0.2f, 20.0f, 0);  // turbulence: 60 ms of low g
  s.run(1000, 1.0f, 5.0f, 0);
  TEST_ASSERT_EQUAL((int)MissionState::Lifted, (int)s.m.state());
}

void test_drone_lands_without_release_no_deploy() {
  Sim s;
  s.arm();
  s.liftTo(30);
  s.run(12000, 1.0f, 3.0f, -3.0f);  // descends at 3 m/s to the ground (alt ~ -6, clamp below)
  TEST_ASSERT_TRUE(s.m.state() == MissionState::Armed);
  bool lost = false;
  for (auto& e : s.events) {
    TEST_ASSERT_TRUE(e.second != MissionEvent::Deploy);
    lost |= e.second == MissionEvent::LiftLost;
  }
  TEST_ASSERT_TRUE(lost);
}

void test_baro_backup_when_accelerometer_dies() {
  Sim s;
  s.arm();
  s.liftTo(40);
  s.imu = false;  // accelerometer stops answering just before the drop
  uint32_t release = s.t;
  s.fall(4000);
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)s.m.state());
  TEST_ASSERT_EQUAL((int)DeployReason::BaroDrop, (int)s.m.reason());
  TEST_ASSERT_TRUE(s.t - release < 1800);
}

void test_without_barometer_freefall_triggers_from_armed() {
  Sim s;
  s.baro = false;
  TEST_ASSERT_EQUAL((int)ArmResult::OkNoBaro, (int)s.arm());
  TEST_ASSERT_FALSE(s.m.liftCheck());
  s.run(2000, 1.0f, 1.0f, 0);
  s.fall(500);
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)s.m.state());
}

void test_arm_rules() {
  Mission m;
  TEST_ASSERT_EQUAL((int)ArmResult::NoAccelerometer, (int)m.arm(0, false, true, 0));
  TEST_ASSERT_EQUAL((int)MissionState::Safe, (int)m.state());
  TEST_ASSERT_EQUAL((int)ArmResult::Ok, (int)m.arm(0, true, true, 1.5f));
  TEST_ASSERT_EQUAL((int)ArmResult::NotSafe, (int)m.arm(0, true, true, 0));
  TEST_ASSERT_TRUE(m.lock() == MissionEvent::None);      // cannot lock while armed
  TEST_ASSERT_TRUE(m.disarm() == MissionEvent::Disarmed);
  TEST_ASSERT_TRUE(m.manualDeploy(100) == MissionEvent::Deploy);  // bench test from SAFE
  TEST_ASSERT_EQUAL((int)DeployReason::Manual, (int)m.reason());
  TEST_ASSERT_TRUE(m.manualDeploy(200) == MissionEvent::None);    // already deployed
  TEST_ASSERT_TRUE(m.disarm() == MissionEvent::None);              // deployed: disarm refused
  TEST_ASSERT_EQUAL((int)ArmResult::NotSafe, (int)m.arm(0, true, true, 0));
  TEST_ASSERT_TRUE(m.lock() == MissionEvent::Locked);
  TEST_ASSERT_EQUAL((int)MissionState::Safe, (int)m.state());
  TEST_ASSERT_EQUAL((int)ArmResult::Ok, (int)m.arm(0, true, true, 0));
}

void test_arm_altitude_is_the_reference() {
  Sim s;
  s.alt = 100.0f;  // armed on a hill / rooftop: lift is measured from here
  s.arm();
  s.run(2000, 1.0f, 1.0f, 1.0f);  // +2 m
  TEST_ASSERT_EQUAL((int)MissionState::Armed, (int)s.m.state());
  s.run(4000, 1.0f, 1.0f, 1.0f);  // +6 m total
  TEST_ASSERT_EQUAL((int)MissionState::Lifted, (int)s.m.state());
}

void test_resume_after_reset() {
  Mission a;
  TEST_ASSERT_TRUE(a.resume(MissionState::Lifted, 50, true, 0) == MissionEvent::Deploy);
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)a.state());
  TEST_ASSERT_EQUAL((int)DeployReason::ResumeAfterReset, (int)a.reason());

  Mission b;
  TEST_ASSERT_TRUE(b.resume(MissionState::Deployed, 50, true, 0) == MissionEvent::Deploy);
  TEST_ASSERT_TRUE(b.deployCommanded());

  Mission c;
  c.resume(MissionState::Armed, 50, true, 3.0f);
  TEST_ASSERT_EQUAL((int)MissionState::Armed, (int)c.state());
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 3.0f, c.armAltM());

  Mission d;
  d.resume(MissionState::Landed, 50, true, 0);
  TEST_ASSERT_EQUAL((int)MissionState::Landed, (int)d.state());
  TEST_ASSERT_TRUE(d.deployCommanded());  // keep the servo released

  Mission e;
  e.resume(MissionState::Safe, 50, true, 0);
  TEST_ASSERT_EQUAL((int)MissionState::Safe, (int)e.state());
}

void test_landed_needs_stillness_and_time() {
  Mission m;
  m.manualDeploy(0);
  for (uint32_t t = 10; t <= 1500; t += 10) m.update({t, 1.0f, 0.5f, NAN, false});
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)m.state());  // too early after deploy
  for (uint32_t t = 1510; t <= 8000; t += 10) m.update({t, 1.0f, 30.0f, NAN, false});
  TEST_ASSERT_EQUAL((int)MissionState::Deployed, (int)m.state());  // rotating
  uint32_t t = 8000;
  for (; t <= 11100 && m.state() != MissionState::Landed; t += 10) m.update({t, 1.0f, 1.0f, NAN, false});
  TEST_ASSERT_EQUAL((int)MissionState::Landed, (int)m.state());
  TEST_ASSERT_TRUE(t - 8000 >= 3000);
}

// ------------------------------------------------------------------ reset recovery
static const uint32_t BUILD = 0x1234ABCD;

void test_crc32_check_value() {
  TEST_ASSERT_EQUAL_HEX32(0xCBF43926, crc32("123456789", 9));
}

void test_power_on_is_fresh() {
  Persist p;
  memset(&p, 0x5A, sizeof p);  // garbage
  BootPlan b = planBoot(p, ResetKind::PowerOn, BUILD);
  TEST_ASSERT_TRUE(b.fresh);
  TEST_ASSERT_FALSE(b.resumeMission);
  TEST_ASSERT_EQUAL_UINT32(1, p.bootCount);
  TEST_ASSERT_TRUE(persistValid(p, BUILD));
}

void test_crash_streak_and_safe_mode() {
  Persist p;
  planBoot(p, ResetKind::PowerOn, BUILD);
  for (int i = 1; i <= 3; i++) {
    BootPlan b = planBoot(p, ResetKind::Crash, BUILD);
    TEST_ASSERT_EQUAL(i, p.crashStreak);
    TEST_ASSERT_EQUAL(i >= 3, b.safeMode);
  }
  TEST_ASSERT_EQUAL_UINT32(4, p.bootCount);
  BootPlan b = planBoot(p, ResetKind::Brownout, BUILD);
  TEST_ASSERT_TRUE(b.safeMode);
  b = planBoot(p, ResetKind::Software, BUILD);  // REBOOT command
  TEST_ASSERT_FALSE(b.safeMode);
  TEST_ASSERT_EQUAL(0, p.crashStreak);
}

void test_resume_plan_in_flight() {
  Persist p;
  planBoot(p, ResetKind::PowerOn, BUILD);
  p.missionState = (uint8_t)MissionState::Lifted;
  p.gyroBias[0] = 0.5f;
  persistSeal(p);
  BootPlan b = planBoot(p, ResetKind::Crash, BUILD);
  TEST_ASSERT_FALSE(b.fresh);
  TEST_ASSERT_TRUE(b.resumeMission);
  TEST_ASSERT_EQUAL((int)MissionState::Lifted, (int)b.resumeState);
  TEST_ASSERT_TRUE(b.skipGyroCal);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, p.gyroBias[0]);
}

void test_stale_or_foreign_state_is_not_trusted() {
  Persist p;
  planBoot(p, ResetKind::PowerOn, BUILD);
  p.missionState = (uint8_t)MissionState::Armed;
  persistSeal(p);

  Persist q = p;
  TEST_ASSERT_TRUE(planBoot(q, ResetKind::Crash, BUILD + 1).fresh);  // new firmware flashed
  Persist r = p;
  r.missionState = (uint8_t)MissionState::Lifted;  // bit flip, CRC not updated
  TEST_ASSERT_TRUE(planBoot(r, ResetKind::Crash, BUILD).fresh);
  Persist s = p;
  TEST_ASSERT_TRUE(planBoot(s, ResetKind::External, BUILD).fresh);  // reset button
  Persist t = p;
  TEST_ASSERT_FALSE(planBoot(t, ResetKind::Software, BUILD).fresh);
}

void test_bus_health_threshold_and_rate_limit() {
  BusHealth h(3, 1000);
  TEST_ASSERT_FALSE(h.fail(0));
  TEST_ASSERT_FALSE(h.fail(10));
  h.ok();  // a success resets the streak
  TEST_ASSERT_FALSE(h.fail(20));
  TEST_ASSERT_FALSE(h.fail(30));
  TEST_ASSERT_TRUE(h.fail(40));
  h.recovered(40);
  for (uint32_t t = 50; t < 1040; t += 10) TEST_ASSERT_FALSE(h.fail(t));  // rate limited
  TEST_ASSERT_TRUE(h.fail(1040));
  TEST_ASSERT_EQUAL_UINT32(1, h.recoveries());
}

void test_servo_duty_and_beacon() {
  TEST_ASSERT_EQUAL_UINT32(819, servoDuty(1000));
  TEST_ASSERT_EQUAL_UINT32(1229, servoDuty(1500));
  TEST_ASSERT_EQUAL_UINT32(1638, servoDuty(2000));
  TEST_ASSERT_EQUAL_UINT32(16383, servoDuty(30000));  // clamped to the period
  TEST_ASSERT_TRUE(beaconOn(0) && beaconOn(320) && beaconOn(610));
  TEST_ASSERT_FALSE(beaconOn(200) || beaconOn(1000) || beaconOn(1900));
  TEST_ASSERT_TRUE(beaconOn(2000));
}

// ------------------------------------------------------------------ black box
static Sample makeSample(uint32_t t) {
  Sample s;
  sampleClear(s, t);
  s.acc[0] = 0.01f; s.acc[2] = 1.0f; s.gyr[1] = -2.5f; s.mag[0] = 20.0f;
  s.pressHpa = 1000.5f; s.altM = 12.25f; s.state = (uint8_t)MissionState::Lifted;
  return s;
}

void test_crc8_check_value() {
  TEST_ASSERT_EQUAL_HEX8(0xF4, crc8((const uint8_t*)"123456789", 9));
}

void test_blackbox_roundtrip_all_types() {
  std::vector<uint8_t> buf;
  uint8_t rec[BB_MAX_RECORD];
  auto put = [&](size_t n) { buf.insert(buf.end(), rec, rec + n); };
  put(bbEncodeBoot({10, 7, BUILD, (uint8_t)ResetKind::Crash, 1, 3}, rec));
  put(bbEncodeSample(makeSample(20), rec));
  put(bbEncodeEvent(30, LogEvent::Mission, MissionState::Deployed, (int32_t)MissionEvent::Deploy, "freefall h=29.8m", rec));

  size_t pos = 0;
  uint32_t skipped = 0;
  BbRecord r;
  char line[200];
  TEST_ASSERT_TRUE(bbNext(buf.data(), buf.size(), &pos, &r, &skipped));
  bbFormat(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("B,10,7,crash/watchdog,1,3,1234ABCD", line);
  TEST_ASSERT_TRUE(bbNext(buf.data(), buf.size(), &pos, &r, &skipped));
  bbFormat(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("S,20,0.0100,nan,1.0000,nan,-2.500,nan,20.00,nan,nan,1000.50,nan,12.25,nan,2", line);
  TEST_ASSERT_TRUE(bbNext(buf.data(), buf.size(), &pos, &r, &skipped));
  bbFormat(r, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("E,30,DEPLOY,DEPLOYED,5,freefall h=29.8m", line);
  TEST_ASSERT_FALSE(bbNext(buf.data(), buf.size(), &pos, &r, &skipped));
  TEST_ASSERT_EQUAL_UINT32(0, skipped);
}

static std::vector<uint8_t> samples(int n) {
  std::vector<uint8_t> buf;
  uint8_t rec[BB_MAX_RECORD];
  for (int i = 0; i < n; i++) {
    size_t k = bbEncodeSample(makeSample(100 + i), rec);
    buf.insert(buf.end(), rec, rec + k);
  }
  return buf;
}

static int countRecords(const std::vector<uint8_t>& buf, uint32_t* skipped, std::vector<uint32_t>* times = nullptr) {
  size_t pos = 0;
  BbRecord r;
  int n = 0;
  *skipped = 0;
  while (bbNext(buf.data(), buf.size(), &pos, &r, skipped)) {
    if (times) times->push_back(r.sample.tMs);
    n++;
  }
  return n;
}

void test_blackbox_survives_corruption_and_power_loss() {
  std::vector<uint8_t> buf = samples(10);
  const size_t rl = buf.size() / 10;
  buf[3 * rl + 20] ^= 0xFF;          // damaged record #3
  buf.resize(buf.size() - 7);        // power lost while writing record #9
  uint32_t skipped;
  std::vector<uint32_t> t;
  TEST_ASSERT_EQUAL(8, countRecords(buf, &skipped, &t));
  TEST_ASSERT_TRUE(skipped > 0);
  const uint32_t expect[8] = {100, 101, 102, 104, 105, 106, 107, 108};
  TEST_ASSERT_EQUAL_UINT32_ARRAY(expect, t.data(), 8);
}

void test_blackbox_stray_magic_byte_does_not_hide_records() {
  std::vector<uint8_t> buf = samples(3);
  buf.insert(buf.begin(), {0xA5, 0x02, 0xFF});  // looks like a huge record start
  uint32_t skipped;
  TEST_ASSERT_EQUAL(3, countRecords(buf, &skipped));
  TEST_ASSERT_EQUAL_UINT32(3, skipped);
}

void test_blackbox_event_text_truncated() {
  uint8_t rec[BB_MAX_RECORD];
  char longText[100];
  memset(longText, 'x', sizeof longText - 1);
  longText[99] = 0;
  size_t n = bbEncodeEvent(1, LogEvent::Note, MissionState::Safe, 0, longText, rec);
  TEST_ASSERT_TRUE(n <= BB_MAX_RECORD);
  size_t pos = 0;
  uint32_t sk = 0;
  BbRecord r;
  TEST_ASSERT_TRUE(bbNext(rec, n, &pos, &r, &sk));
  TEST_ASSERT_EQUAL(BB_MAX_TEXT, strlen(r.event.text));
}

void test_log_rate_follows_mission_state() {
  TEST_ASSERT_EQUAL(0, bbSampleIntervalMs(MissionState::Lifted));
  TEST_ASSERT_EQUAL(0, bbSampleIntervalMs(MissionState::Deployed));
  TEST_ASSERT_TRUE(bbSampleIntervalMs(MissionState::Safe) >= 100);
}

// ------------------------------------------------------------------ commands
void test_parse_commands() {
  TEST_ASSERT_EQUAL((int)Cmd::Arm, (int)parseCommand("ARM").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::Arm, (int)parseCommand("  arm \r").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::Disarm, (int)parseCommand("disarm").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::Status, (int)parseCommand("Status").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::LogList, (int)parseCommand("log list").cmd);
  ParsedCmd d = parseCommand("LOG DUMP 12");
  TEST_ASSERT_EQUAL((int)Cmd::LogDump, (int)d.cmd);
  TEST_ASSERT_EQUAL(12, d.arg);
  TEST_ASSERT_EQUAL(-1, parseCommand("log dump").arg);
  TEST_ASSERT_EQUAL((int)Cmd::Unknown, (int)parseCommand("LOG DUMP x").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::Unknown, (int)parseCommand("ARM NOW").cmd);  // no surprises
  TEST_ASSERT_EQUAL((int)Cmd::Unknown, (int)parseCommand("DEPLOYX").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::None, (int)parseCommand("   ").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::TestWdt, (int)parseCommand("test wdt").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::TestPanic, (int)parseCommand("TEST PANIC").cmd);
  TEST_ASSERT_EQUAL((int)Cmd::Unknown, (int)parseCommand("TEST").cmd);
}

void test_line_buffer() {
  LineBuffer lb;
  const char* in = "ARM\r\nSTATUS\n";
  std::vector<std::string> got;
  for (const char* p = in; *p; p++)
    if (lb.push(*p)) got.push_back(lb.line());
  TEST_ASSERT_EQUAL(2, got.size());
  TEST_ASSERT_EQUAL_STRING("ARM", got[0].c_str());
  TEST_ASSERT_EQUAL_STRING("STATUS", got[1].c_str());
  for (int i = 0; i < 100; i++) lb.push('A');  // too long: dropped, not truncated into a command
  TEST_ASSERT_FALSE(lb.push('\n'));
  for (const char* p = "LOCK\n"; *p; p++)
    if (lb.push(*p)) TEST_ASSERT_EQUAL_STRING("LOCK", lb.line());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_drop_deploys_on_freefall_within_120ms);
  RUN_TEST(test_no_deploy_on_bench_before_lift);
  RUN_TEST(test_short_low_g_in_flight_is_ignored);
  RUN_TEST(test_drone_lands_without_release_no_deploy);
  RUN_TEST(test_baro_backup_when_accelerometer_dies);
  RUN_TEST(test_without_barometer_freefall_triggers_from_armed);
  RUN_TEST(test_arm_rules);
  RUN_TEST(test_arm_altitude_is_the_reference);
  RUN_TEST(test_resume_after_reset);
  RUN_TEST(test_landed_needs_stillness_and_time);
  RUN_TEST(test_crc32_check_value);
  RUN_TEST(test_power_on_is_fresh);
  RUN_TEST(test_crash_streak_and_safe_mode);
  RUN_TEST(test_resume_plan_in_flight);
  RUN_TEST(test_stale_or_foreign_state_is_not_trusted);
  RUN_TEST(test_bus_health_threshold_and_rate_limit);
  RUN_TEST(test_servo_duty_and_beacon);
  RUN_TEST(test_crc8_check_value);
  RUN_TEST(test_blackbox_roundtrip_all_types);
  RUN_TEST(test_blackbox_survives_corruption_and_power_loss);
  RUN_TEST(test_blackbox_stray_magic_byte_does_not_hide_records);
  RUN_TEST(test_blackbox_event_text_truncated);
  RUN_TEST(test_log_rate_follows_mission_state);
  RUN_TEST(test_parse_commands);
  RUN_TEST(test_line_buffer);
  return UNITY_END();
}
