/*
 * E-Cube firmware (ESP32-S3 / ESP32), PlatformIO + Arduino framework.
 *
 * Sensor streaming
 *   Scans the I2C bus at boot and enables whatever it recognises (see lib/ecube_core):
 *     accel+gyro  : MPU6050 / 6500 / 9250 / 9255 + clones (0x68/0x69)
 *     accel only  : ADXL345 (0x53)
 *     magnetometer: HMC5883L (0x1E), QMC5883L (0x0D), QMC5883P (0x2C)
 *     barometer   : BMP180 (0x77)
 *     humidity    : DHT11 on DHT_PIN (optional, own task on core 0)
 *   100 Hz CSV over USB:  t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum,state
 *   Lines starting with '#' are informational, '!' are command replies (black-box dumps).
 *
 * Recovery system
 *   Parachute  : state machine in lib/ecube_core/mission.h, servo on SERVO_PIN,
 *                landing beacon on BUZZER_PIN. Armed over serial (ARM).
 *   Faults     : task watchdog, I2C bus recovery + sensor re-detection, mission state kept
 *                across resets (a reset in flight deploys immediately), safe mode after
 *                3 crashes in a row.
 *   Black box  : every event + samples (100 Hz in flight) in internal flash (blackbox_fs).
 *
 * Commands (type them in `pio device monitor`, or use viewer/ecube_ctl.py):
 *   STATUS  ARM  DISARM  DEPLOY  LOCK  LOG LIST  LOG DUMP <n>  LOG ERASE  REBOOT
 *   TEST WDT  TEST PANIC  HELP
 *
 * Pins come from platformio.ini (build_flags), one environment per board.
 */
#include <Arduino.h>
#include <Wire.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <math.h>

#include "blackbox.h"
#include "blackbox_fs.h"
#include "bmp180.h"
#include "command.h"
#include "dht11.h"
#include "mission.h"
#include "recovery.h"
#include "sensors.h"
#include "telemetry.h"

#ifndef I2C_SDA
#define I2C_SDA 36
#endif
#ifndef I2C_SCL
#define I2C_SCL 35
#endif
#ifndef DHT_PIN
#define DHT_PIN -1  // -1 = no DHT11
#endif
#ifndef SERVO_PIN
#define SERVO_PIN -1  // -1 = not wired: the logic runs, nothing moves
#endif
#ifndef SERVO_LOCK_US
#define SERVO_LOCK_US 1000  // pulse width holding the parachute latch closed
#endif
#ifndef SERVO_RELEASE_US
#define SERVO_RELEASE_US 2000  // pulse width releasing the parachute
#endif
#ifndef BUZZER_PIN
#define BUZZER_PIN -1  // active buzzer (on = HIGH)
#endif

static const char* FW_VERSION = "1.2";
static const uint32_t SERIAL_BAUD = 460800;    // ignored by native USB CDC, used by UART boards
static const uint32_t I2C_HZ = 400000;
static const uint16_t SAMPLE_PERIOD_MS = 10;   // 100 Hz
static const uint32_t INFO_PERIOD_MS = 5000;   // repeat "# found" / "# fields"
static const uint16_t GYRO_CAL_SAMPLES = 400;  // ~1.6 s
static const uint8_t GYRO_CAL_TRIES = 3;
static const uint32_t DHT_PERIOD_MS = 2000;    // DHT11 needs >= 1 s between reads

// ------------------------------------------------------------ Wire adapter
class WireBus : public ecube::I2CBus {
 public:
  bool present(uint8_t a) override {
    Wire.beginTransmission(a);
    return Wire.endTransmission() == 0;
  }
  bool write(uint8_t a, uint8_t reg, uint8_t v) override {
    Wire.beginTransmission(a);
    Wire.write(reg);
    Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  bool read(uint8_t a, uint8_t reg, uint8_t* buf, size_t n) override {
    Wire.beginTransmission(a);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)a, (int)n) != (int)n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
  }
};

static WireBus bus;
static ecube::Detected det;
static ecube::BaroSampler baro(1, 200);
static ecube::BusHealth busHealth(10, 1000);
static ecube::Mission mission;
static ecube::LineBuffer cmdLine;
static float gyroBias[3] = {0, 0, 0};
static char foundStr[160];

// Survives watchdog / panic / software resets (not power-off). Validated by CRC + build id.
RTC_NOINIT_ATTR static ecube::Persist persist;
static ecube::BootPlan bootPlan;
static ecube::ResetKind resetKind;
static uint32_t buildId;
static bool streakCleared = false;
static uint32_t landedAt = 0;
static uint32_t chirpUntil = 0;

// ------------------------------------------------------------ helpers
static ecube::ResetKind mapReset(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return ecube::ResetKind::PowerOn;
    case ESP_RST_SW: return ecube::ResetKind::Software;
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return ecube::ResetKind::Crash;
    case ESP_RST_BROWNOUT: return ecube::ResetKind::Brownout;
    case ESP_RST_EXT: return ecube::ResetKind::External;
    default: return ecube::ResetKind::Other;
  }
}

static void savePersist() {
  persist.missionState = (uint8_t)mission.state();
  ecube::persistSeal(persist);
}

static void logEvent(ecube::LogEvent code, int32_t arg, const char* text) {
  uint8_t rec[ecube::BB_MAX_RECORD];
  size_t n = ecube::bbEncodeEvent(millis(), code, mission.state(), arg, text, rec);
  bbfs::push(rec, n);
  bbfs::flushSoon();
}

static void servoApply() {
#if SERVO_PIN >= 0
  static int last = -1;
  int want = mission.deployCommanded() ? 1 : 0;
  if (want == last) return;
  last = want;
  ledcWrite(SERVO_PIN, ecube::servoDuty(want ? SERVO_RELEASE_US : SERVO_LOCK_US, 14, 50));
#endif
}

static void onMissionEvent(ecube::MissionEvent e) {
  if (e == ecube::MissionEvent::None) return;
  servoApply();  // first: the parachute must not wait for logging
  char text[48];
  snprintf(text, sizeof text, "%s h=%.1fm max=%.1fm", ecube::deployReasonName(mission.reason()),
           (double)(baro.altitudeM() - mission.armAltM()), (double)mission.maxHeightM());
  if (e == ecube::MissionEvent::Landed) landedAt = millis();
  if (e == ecube::MissionEvent::Armed || e == ecube::MissionEvent::Disarmed) chirpUntil = millis() + 300;
  savePersist();
  logEvent(ecube::LogEvent::Mission, (int32_t)e, text);
  Serial.printf("# event %s state=%s %s\n", ecube::missionEventName(e), ecube::missionStateName(mission.state()),
                text);
}

static void buzzerApply(uint32_t now) {
#if BUZZER_PIN >= 0
  bool on = (int32_t)(chirpUntil - now) > 0 ||
            (mission.state() == ecube::MissionState::Landed && ecube::beaconOn(now - landedAt));
  digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
#else
  (void)now;
#endif
}

// ------------------------------------------------------------ DHT11 task
#if DHT_PIN >= 0
static portMUX_TYPE dhtDataMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE dhtTimingMux = portMUX_INITIALIZER_UNLOCKED;
static float dhtHum = NAN, dhtTemp = NAN;
static uint32_t dhtFails = 0;

// Waits while the pin stays at `level`; returns how long it stayed, or -1 on timeout.
static int32_t dhtLevelTime(int level, uint32_t timeoutUs) {
  uint32_t t0 = micros();
  while (digitalRead(DHT_PIN) == level) {
    if (micros() - t0 > timeoutUs) return -1;
  }
  return (int32_t)(micros() - t0);
}

static bool dhtReadOnce(uint8_t out[5]) {
  uint16_t high[40];
  pinMode(DHT_PIN, OUTPUT);
  digitalWrite(DHT_PIN, LOW);
  vTaskDelay(pdMS_TO_TICKS(20));  // start signal >= 18 ms
  bool ok = true;
  pinMode(DHT_PIN, INPUT_PULLUP);  // release the line; the sensor answers after 20-40 us
  // The ~4 ms bit train is timed with interrupts off on this core, so a context switch
  // cannot stretch a pulse. Every wait has a timeout: a missing sensor cannot hang us.
  taskENTER_CRITICAL(&dhtTimingMux);
  if (dhtLevelTime(HIGH, 200) < 0 || dhtLevelTime(LOW, 150) < 0 || dhtLevelTime(HIGH, 150) < 0) {
    ok = false;
  }
  for (int i = 0; ok && i < 40; i++) {
    if (dhtLevelTime(LOW, 150) < 0) { ok = false; break; }
    int32_t w = dhtLevelTime(HIGH, 150);
    if (w < 0) { ok = false; break; }
    high[i] = (uint16_t)w;
  }
  taskEXIT_CRITICAL(&dhtTimingMux);
  return ok && ecube::dhtPulsesToBytes(high, out);
}

static void dhtTask(void*) {
  esp_task_wdt_add(nullptr);
  vTaskDelay(pdMS_TO_TICKS(1500));  // sensor power-up time
  for (;;) {
    esp_task_wdt_reset();
    uint8_t raw[5];
    float h, t;
    bool ok = dhtReadOnce(raw) && ecube::dht11Decode(raw, &h, &t);
    taskENTER_CRITICAL(&dhtDataMux);
    if (ok) {
      dhtHum = h;
      dhtTemp = t;
      dhtFails = 0;
    } else if (++dhtFails >= 3) {  // stale after 3 failed reads in a row
      dhtHum = dhtTemp = NAN;
    }
    taskEXIT_CRITICAL(&dhtDataMux);
    vTaskDelay(pdMS_TO_TICKS(DHT_PERIOD_MS));
  }
}

static void dhtGet(float* h, float* t) {
  taskENTER_CRITICAL(&dhtDataMux);
  *h = dhtHum;
  *t = dhtTemp;
  taskEXIT_CRITICAL(&dhtDataMux);
}
#endif

// ------------------------------------------------------------ sensors
static void scanBus() {
  Serial.print("# i2c addresses:");
  for (uint8_t a = 1; a < 127; a++) {
    if (bus.present(a)) Serial.printf(" 0x%02X", a);
  }
  Serial.println();
}

static void initSensors(bool waitForImu) {
  det = ecube::detect(bus);
  if (det.baro && !baro.begin(bus)) {
    det.baro = false;
    Serial.println("# BMP180 calibration unreadable, barometer disabled");
  }
  ecube::describe(det, foundStr, sizeof(foundStr));
  if (det.unknownMag) {
    Serial.printf("# unknown device at 0x%02X (chip-id 0x%02X), magnetometer not enabled\n", det.unknownMagAddr,
                  det.unknownMagId);
  }
  if (det.unknownBaro) Serial.printf("# unsupported pressure sensor at 0x77 chip-id 0x%02X\n", det.baroId);
  if (det.imu == ecube::Imu::Mpu) {
    ecube::mpuInit(bus, det.imuAddr);
    if (waitForImu) delay(100);
  } else if (det.imu == ecube::Imu::Adxl) {
    ecube::adxlInit(bus);
  }
  if (det.mag != ecube::Mag::None) ecube::magInit(bus, det.mag);
}

static void calibrateGyro() {
  ecube::GyroCal cal;
  for (uint8_t attempt = 1; attempt <= GYRO_CAL_TRIES; attempt++) {
    cal.reset();
    while (cal.count() < GYRO_CAL_SAMPLES) {
      float a[3], g[3];
      if (ecube::mpuRead(bus, det.imuAddr, a, g)) cal.add(g);
      delay(4);
    }
    float sd = cal.maxStd();
    if (sd <= ecube::GYRO_STILL_MAX_STD_DPS) {
      cal.mean(gyroBias);
      Serial.printf("# gyro bias %.3f %.3f %.3f dps (noise %.3f)\n", gyroBias[0], gyroBias[1], gyroBias[2], sd);
      return;
    }
    Serial.printf("# gyro calibration: board moved (noise %.2f dps), retry %u/%u\n", sd, attempt, GYRO_CAL_TRIES);
  }
  cal.mean(gyroBias);
  Serial.println("# WARNING gyro bias taken while moving; reset the board while it is still");
}

// Unsticks a slave holding SDA low (e.g. reset in the middle of a transfer):
// 9 clock pulses, a STOP condition, then the driver and every sensor are restarted.
static void recoverI2C(uint32_t now) {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && digitalRead(I2C_SDA) == LOW; i++) {
    digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(5);
  }
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);  // STOP: SDA low -> high while SCL is high
  digitalWrite(I2C_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA, HIGH);
  delayMicroseconds(5);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_HZ);

  ecube::Imu imuBefore = det.imu;
  float p0 = baro.referencePa();
  initSensors(false);
  if (det.baro) baro.setReferencePa(p0);  // keep altitudes comparable
  busHealth.recovered(now);
  logEvent(ecube::LogEvent::I2cRecovery, (int32_t)busHealth.recoveries(), foundStr);
  Serial.printf("# i2c recovery #%lu, found ;%s\n", (unsigned long)busHealth.recoveries(), foundStr);
  if (imuBefore != ecube::Imu::None && det.imu == ecube::Imu::None) {
    logEvent(ecube::LogEvent::Sensors, 0, "IMU lost: barometer backup only");
    Serial.println("# WARNING accelerometer lost: parachute relies on the barometer backup");
  }
}

// ------------------------------------------------------------ commands
static bool groundState() {
  return mission.state() == ecube::MissionState::Safe || mission.state() == ecube::MissionState::Landed;
}

static void printStatus() {
  Serial.printf("# status fw=%s state=%s reason=%s h=%+.1fm max=%.1fm lift_check=%s\n", FW_VERSION,
                ecube::missionStateName(mission.state()), ecube::deployReasonName(mission.reason()),
                (double)(baro.altitudeM() - mission.armAltM()), (double)mission.maxHeightM(),
                mission.liftCheck() ? "yes" : "no");
  Serial.printf("# status boot=%lu reset=%s crash_streak=%u safe_mode=%s i2c_fail=%lu i2c_recoveries=%lu\n",
                (unsigned long)persist.bootCount, ecube::resetKindName(resetKind), persist.crashStreak,
                bootPlan.safeMode ? "YES" : "no", (unsigned long)busHealth.failures(),
                (unsigned long)busHealth.recoveries());
  Serial.printf("# status servo_pin=%d buzzer_pin=%d blackbox=%s file=%lu used=%u/%u dropped=%lu\n", SERVO_PIN,
                BUZZER_PIN, bbfs::active() ? "on" : "off", (unsigned long)bbfs::currentFile(),
                (unsigned)bbfs::usedBytes(), (unsigned)bbfs::totalBytes(), (unsigned long)bbfs::dropped());
  Serial.printf("# found ;%s\n", foundStr);
}

// Command replies must not be dropped like stream lines: let the USB writes wait.
static void reliableSerial(bool on) {
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(on ? 200 : 0);
#else
  (void)on;
#endif
}

static void handleCommand(const char* line) {
  ecube::ParsedCmd pc = ecube::parseCommand(line);
  if (pc.cmd == ecube::Cmd::None) return;
  logEvent(ecube::LogEvent::Command, (int32_t)pc.cmd, line);
  reliableSerial(true);
  uint32_t now = millis();
  switch (pc.cmd) {
    case ecube::Cmd::Status:
      printStatus();
      break;
    case ecube::Cmd::Arm: {
      ecube::ArmResult r = mission.arm(now, det.imu != ecube::Imu::None, det.baro, baro.altitudeM());
      Serial.printf("# ARM: %s\n", ecube::armResultText(r));
      if (r == ecube::ArmResult::Ok || r == ecube::ArmResult::OkNoBaro) {
        persist.p0Pa = baro.referencePa();
        persist.armAltM = mission.armAltM();
        if (bootPlan.safeMode) Serial.println("# WARNING armed in SAFE MODE (board has been crashing)");
        onMissionEvent(ecube::MissionEvent::Armed);
      }
      break;
    }
    case ecube::Cmd::Disarm: {
      ecube::MissionEvent e = mission.disarm();
      if (e == ecube::MissionEvent::None) Serial.println("# DISARM: refused (not armed, or already deployed: use LOCK)");
      onMissionEvent(e);
      break;
    }
    case ecube::Cmd::Deploy: {
      ecube::MissionEvent e = mission.manualDeploy(now);
      if (e == ecube::MissionEvent::None) Serial.println("# DEPLOY: already deployed");
      onMissionEvent(e);
      break;
    }
    case ecube::Cmd::Lock: {
      ecube::MissionEvent e = mission.lock();
      if (e == ecube::MissionEvent::None) Serial.println("# LOCK: refused while armed (DISARM first)");
      onMissionEvent(e);
      break;
    }
    case ecube::Cmd::LogList:
      bbfs::list(Serial);
      break;
    case ecube::Cmd::LogDump:
      if (!groundState()) Serial.println("!ERR,not while armed or in flight");
      else bbfs::dump(pc.arg, Serial);
      break;
    case ecube::Cmd::LogErase:
      if (mission.state() != ecube::MissionState::Safe) Serial.println("!ERR,only in SAFE");
      else bbfs::eraseAll(Serial);
      break;
    case ecube::Cmd::Reboot:
      Serial.println("# rebooting");
      Serial.flush();
      persist.crashStreak = 0;
      savePersist();
      delay(50);
      esp_restart();
      break;
    case ecube::Cmd::TestWdt:
      Serial.println("# TEST: hanging the loop, the watchdog should reset the board in ~5 s");
      Serial.flush();
      for (;;) {
        __asm__ __volatile__("nop");  // a real hang the compiler cannot remove
      }
    case ecube::Cmd::TestPanic:
      Serial.println("# TEST: crashing now");
      Serial.flush();
      abort();
    case ecube::Cmd::Help:
      Serial.println("# commands: STATUS ARM DISARM DEPLOY LOCK | LOG LIST, LOG DUMP <n>, LOG ERASE | REBOOT | TEST WDT, TEST PANIC");
      break;
    default:
      Serial.printf("# unknown command '%s' (HELP)\n", line);
      break;
  }
  reliableSerial(false);
}

static void pollSerial() {
  int budget = 64;  // never let a flood of input starve the loop
  while (budget-- > 0 && Serial.available() > 0) {
    if (cmdLine.push((char)Serial.read())) handleCommand(cmdLine.line());
  }
}

static void printInfo() {
  Serial.printf("# found ;%s\n", foundStr);
  Serial.printf("# fields %s\n", ecube::FIELD_NAMES);
  Serial.printf("# mission state=%s\n", ecube::missionStateName(mission.state()));
  if (busHealth.failures() || baro.errors() || bbfs::dropped()) {
    Serial.printf("# errors i2c=%lu baro=%lu bb_dropped=%lu\n", (unsigned long)busHealth.failures(),
                  (unsigned long)baro.errors(), (unsigned long)bbfs::dropped());
  }
}

// ------------------------------------------------------------ setup
void setup() {
  // 1. Decide how to start, and if we were in the air, release the parachute FIRST.
  buildId = ecube::crc32(__DATE__ " " __TIME__, sizeof(__DATE__ " " __TIME__) - 1);
  resetKind = mapReset(esp_reset_reason());
  bootPlan = ecube::planBoot(persist, resetKind, buildId);
  bool inFlight = bootPlan.resumeMission && bootPlan.resumeState != ecube::MissionState::Armed;
#if SERVO_PIN >= 0
  ledcAttach(SERVO_PIN, 50, 14);
  ledcWrite(SERVO_PIN, ecube::servoDuty(inFlight ? SERVO_RELEASE_US : SERVO_LOCK_US, 14, 50));
#else
  (void)inFlight;
#endif
#if BUZZER_PIN >= 0
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
#endif

  Serial.begin(SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);  // native USB: never stall the 100 Hz loop when no host is reading
#endif
  if (!bootPlan.resumeMission) delay(300);
  Serial.printf("# E-CUBE firmware %s build %08lX\n", FW_VERSION, (unsigned long)buildId);
  Serial.printf("# boot %lu reset=%s crash_streak=%u%s\n", (unsigned long)persist.bootCount,
                ecube::resetKindName(resetKind), persist.crashStreak, bootPlan.fresh ? " (fresh start)" : "");
  if (bootPlan.safeMode) {
    Serial.printf("# SAFE MODE: %u crashes in a row; humidity + black box disabled. REBOOT to retry.\n",
                  persist.crashStreak);
  }

  // 2. Black box (skipped in safe mode: flash could be what is crashing us).
  if (!bootPlan.safeMode) {
    if (!bbfs::begin()) Serial.println("# WARNING black box unavailable (flash filesystem)");
  }
  uint8_t rec[ecube::BB_MAX_RECORD];
  ecube::BbBoot b{millis(), persist.bootCount, buildId, (uint8_t)resetKind, (uint8_t)bootPlan.safeMode,
                  persist.crashStreak};
  bbfs::push(rec, ecube::bbEncodeBoot(b, rec));

  // 3. Sensors.
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_HZ);
  Serial.printf("# I2C SDA=%d SCL=%d  DHT=%d  SERVO=%d  BUZZER=%d\n", I2C_SDA, I2C_SCL, DHT_PIN, SERVO_PIN,
                BUZZER_PIN);
  if (!bootPlan.resumeMission) scanBus();
  initSensors(!bootPlan.resumeMission);
  Serial.printf("# found ;%s\n", foundStr);
  logEvent(ecube::LogEvent::Sensors, 0, foundStr);
  if (bootPlan.safeMode) logEvent(ecube::LogEvent::SafeMode, persist.crashStreak, "");

  if (det.imu == ecube::Imu::Mpu) {
    if (bootPlan.skipGyroCal) {
      memcpy(gyroBias, persist.gyroBias, sizeof gyroBias);
      Serial.println("# resuming: saved gyro bias used, no calibration");
    } else {
      Serial.println("# calibrating gyro; keep the cube still");
      calibrateGyro();
      memcpy(persist.gyroBias, gyroBias, sizeof gyroBias);
    }
  } else if (det.imu == ecube::Imu::Adxl) {
    Serial.println("# accelerometer only (no gyro): viewer will use tilt + compass");
  } else {
    Serial.println("# WARNING no accelerometer found; check I2C pins / wiring (parachute cannot be armed)");
  }

  // 4. Mission: resume what we were doing before the reset.
  if (bootPlan.resumeMission) {
    if (det.baro) baro.setReferencePa(persist.p0Pa);
    ecube::MissionEvent e = mission.resume(bootPlan.resumeState, millis(), det.baro, persist.armAltM);
    Serial.printf("# resumed mission state %s after %s reset\n", ecube::missionStateName(mission.state()),
                  ecube::resetKindName(resetKind));
    onMissionEvent(e);
  }
  servoApply();
  savePersist();

#if DHT_PIN >= 0
  // Core 0: the Arduino loop runs on core 1, so the DHT timing never delays the IMU stream.
  if (!bootPlan.safeMode) xTaskCreatePinnedToCore(dhtTask, "dht11", 3072, nullptr, 1, nullptr, 0);
#endif

  enableLoopWDT();  // loop() must come back within the watchdog timeout (5 s) or we reset
  Serial.printf("# fields %s\n", ecube::FIELD_NAMES);
  Serial.printf("# mission state=%s (type HELP for commands)\n", ecube::missionStateName(mission.state()));
  Serial.println("# READY");
}

// ------------------------------------------------------------ loop
void loop() {
  static uint32_t next = millis();
  static uint32_t nextInfo = millis() + INFO_PERIOD_MS;
  static uint32_t lastLogged = 0;
  static bool baroNew = false;
  uint32_t now = millis();

  if (det.baro && baro.step(bus, now)) baroNew = true;
  pollSerial();
  buzzerApply(now);
  if (!streakCleared && now > ecube::STABLE_AFTER_MS) {  // running fine for a minute: not crash-looping
    streakCleared = true;
    if (persist.crashStreak) {
      persist.crashStreak = 0;
      savePersist();
    }
  }

  if ((int32_t)(now - next) < 0) return;
  // Fell far behind (e.g. a blocked serial port): resync instead of bursting old samples.
  if ((int32_t)(now - next) > 5 * SAMPLE_PERIOD_MS) next = now;
  next += SAMPLE_PERIOD_MS;

  ecube::Sample s;
  ecube::sampleClear(s, now);
  bool imuOk = true;
  if (det.imu == ecube::Imu::Mpu) {
    imuOk = ecube::mpuRead(bus, det.imuAddr, s.acc, s.gyr);
    if (imuOk) {
      for (int i = 0; i < 3; i++) s.gyr[i] -= gyroBias[i];
    } else {
      for (int i = 0; i < 3; i++) s.acc[i] = s.gyr[i] = NAN;
    }
  } else if (det.imu == ecube::Imu::Adxl) {
    imuOk = ecube::adxlRead(bus, s.acc);
    if (!imuOk) s.acc[0] = s.acc[1] = s.acc[2] = NAN;
  }
  bool magOk = det.mag == ecube::Mag::None || ecube::magRead(bus, det.mag, s.mag);
  if (det.imu != ecube::Imu::None || det.mag != ecube::Mag::None) {
    if (imuOk && magOk) busHealth.ok();
    else if (busHealth.fail(now)) recoverI2C(now);
  }

  if (det.baro) {
    s.pressHpa = baro.pressureHpa();
    s.tempC = baro.tempC();
    s.altM = baro.altitudeM();
  }
#if DHT_PIN >= 0
  float dh, dt;
  dhtGet(&dh, &dt);
  s.humidityPct = dh;
  if (isnan(s.tempC)) s.tempC = dt;  // BMP180 temperature is better; DHT11 only as fallback
#endif

  // Parachute logic runs on every sample, before anything slow.
  float accG = sqrtf(s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]);
  float gyroDps = sqrtf(s.gyr[0] * s.gyr[0] + s.gyr[1] * s.gyr[1] + s.gyr[2] * s.gyr[2]);
  ecube::MissionInput in{now, accG, gyroDps, s.altM, baroNew};
  baroNew = false;
  onMissionEvent(mission.update(in));
  s.state = (uint8_t)mission.state();

  char line[200];
  ecube::formatSample(s, line, sizeof(line));
  Serial.println(line);

  uint16_t every = ecube::bbSampleIntervalMs(mission.state());
  if (every == 0 || now - lastLogged >= every) {
    uint8_t rec[ecube::BB_MAX_RECORD];
    bbfs::push(rec, ecube::bbEncodeSample(s, rec));
    lastLogged = now;
  }

  if ((int32_t)(now - nextInfo) >= 0) {
    printInfo();
    nextInfo = now + INFO_PERIOD_MS;
  }
}
