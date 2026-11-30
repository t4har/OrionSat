// Host unit tests for lib/ecube_core.   Run:  pio test -e native
#include <math.h>
#include <string.h>
#include <unity.h>

#include <vector>

#include "bmp180.h"
#include "dht11.h"
#include "sensors.h"
#include "telemetry.h"

using namespace ecube;

// ------------------------------------------------------------------ fake I2C bus
struct Write {
  uint8_t addr, reg, val;
};

class FakeBus : public I2CBus {
 public:
  bool dev[128] = {};
  uint8_t regs[128][256] = {};
  std::vector<Write> log;
  bool failReads = false;
  // BMP180 emulation: a write to 0xF4 loads the requested raw value into 0xF6..0xF8
  int32_t bmpUT = 0, bmpUPshifted = 0;

  void add(uint8_t a) { dev[a] = true; }
  bool present(uint8_t a) override { return a < 128 && dev[a]; }
  bool write(uint8_t a, uint8_t reg, uint8_t v) override {
    if (!present(a)) return false;
    regs[a][reg] = v;
    log.push_back({a, reg, v});
    if (a == BMP_ADDR && reg == 0xF4) {
      if (v == 0x2E) {
        regs[a][0xF6] = (uint8_t)(bmpUT >> 8);
        regs[a][0xF7] = (uint8_t)bmpUT;
      } else {
        regs[a][0xF6] = (uint8_t)(bmpUPshifted >> 16);
        regs[a][0xF7] = (uint8_t)(bmpUPshifted >> 8);
        regs[a][0xF8] = (uint8_t)bmpUPshifted;
      }
    }
    return true;
  }
  bool read(uint8_t a, uint8_t reg, uint8_t* buf, size_t n) override {
    if (failReads || !present(a)) return false;
    for (size_t i = 0; i < n; i++) buf[i] = regs[a][(reg + i) & 0xFF];
    return true;
  }
};

// BMP180 datasheet worked example (section 3.5)
static const uint8_t DATASHEET_CAL[22] = {
    0x01, 0x98,  // AC1 = 408
    0xFF, 0xB8,  // AC2 = -72
    0xC7, 0xD1,  // AC3 = -14383
    0x7F, 0xE5,  // AC4 = 32741
    0x7F, 0xF5,  // AC5 = 32757
    0x5A, 0x71,  // AC6 = 23153
    0x18, 0x2E,  // B1  = 6190
    0x00, 0x04,  // B2  = 4
    0x80, 0x00,  // MB  = -32768
    0xDD, 0xF9,  // MC  = -8711
    0x0B, 0x34,  // MD  = 2868
};
static const int32_t DATASHEET_UT = 27898, DATASHEET_UP = 23843;

void setUp() {}
void tearDown() {}

// ------------------------------------------------------------------ BMP180
void test_bmp_parse_calib_signedness() {
  Bmp180Calib c = bmpParseCalib(DATASHEET_CAL);
  TEST_ASSERT_EQUAL_INT16(408, c.ac1);
  TEST_ASSERT_EQUAL_INT16(-72, c.ac2);
  TEST_ASSERT_EQUAL_INT16(-14383, c.ac3);
  TEST_ASSERT_EQUAL_UINT16(32741, c.ac4);
  TEST_ASSERT_EQUAL_UINT16(23153, c.ac6);
  TEST_ASSERT_EQUAL_INT16(-32768, c.mb);
  TEST_ASSERT_EQUAL_INT16(-8711, c.mc);
  TEST_ASSERT_EQUAL_INT16(2868, c.md);
  TEST_ASSERT_TRUE(bmpCalibValid(DATASHEET_CAL));
}

void test_bmp_calib_invalid_when_bus_floats() {
  uint8_t ff[22];
  memset(ff, 0xFF, sizeof ff);
  TEST_ASSERT_FALSE(bmpCalibValid(ff));
  uint8_t zero[22] = {};
  TEST_ASSERT_FALSE(bmpCalibValid(zero));
}

void test_bmp_compute_matches_datasheet_example() {
  Bmp180Calib c = bmpParseCalib(DATASHEET_CAL);
  int32_t t10 = 0, p = 0;
  TEST_ASSERT_TRUE(bmpCompute(c, DATASHEET_UT, DATASHEET_UP, 0, &t10, &p));
  TEST_ASSERT_EQUAL_INT32(150, t10);   // 15.0 C
  TEST_ASSERT_EQUAL_INT32(69964, p);   // 699.64 hPa
}

void test_pressure_altitude() {
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, pressureAltitude(101325.0f, 101325.0f));
  // standard atmosphere: 898.76 hPa is ~1000 m above 1013.25 hPa
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 1000.0f, pressureAltitude(89876.0f, 101325.0f));
  TEST_ASSERT_TRUE(isnan(pressureAltitude(1000.0f, 0.0f)));
}

void test_baro_sampler_non_blocking_cycle() {
  FakeBus bus;
  bus.add(BMP_ADDR);
  memcpy(&bus.regs[BMP_ADDR][0xAA], DATASHEET_CAL, 22);
  bus.bmpUT = DATASHEET_UT;
  bus.bmpUPshifted = DATASHEET_UP << 8;  // oss = 0 -> raw is shifted by 8
  BaroSampler s(0, 200);
  TEST_ASSERT_TRUE(s.begin(bus));

  TEST_ASSERT_FALSE(s.step(bus, 0));   // starts the temperature conversion immediately
  TEST_ASSERT_EQUAL_HEX8(0x2E, bus.regs[BMP_ADDR][0xF4]);
  TEST_ASSERT_FALSE(s.step(bus, 4));   // conversion not finished
  TEST_ASSERT_FALSE(s.step(bus, 5));   // reads UT, starts pressure (oss 0 -> 0x34)
  TEST_ASSERT_EQUAL_HEX8(0x34, bus.regs[BMP_ADDR][0xF4]);
  TEST_ASSERT_FALSE(s.step(bus, 9));
  TEST_ASSERT_TRUE(s.step(bus, 10));   // pressure ready
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 15.0f, s.tempC());
  TEST_ASSERT_FLOAT_WITHIN(1e-2, 699.64f, s.pressureHpa());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, s.altitudeM());  // first sample is the reference

  TEST_ASSERT_FALSE(s.step(bus, 100));  // next cycle only after the 200 ms period
  TEST_ASSERT_FALSE(s.step(bus, 200));  // period elapsed: new conversion starts
  TEST_ASSERT_EQUAL_HEX8(0x2E, bus.regs[BMP_ADDR][0xF4]);
}

void test_baro_sampler_counts_errors() {
  FakeBus bus;
  bus.add(BMP_ADDR);
  memcpy(&bus.regs[BMP_ADDR][0xAA], DATASHEET_CAL, 22);
  BaroSampler s(0, 200);
  TEST_ASSERT_TRUE(s.begin(bus));
  s.step(bus, 0);
  bus.failReads = true;
  s.step(bus, 10);
  TEST_ASSERT_EQUAL_UINT32(1, s.errors());
  TEST_ASSERT_TRUE(isnan(s.pressureHpa()));
}

// ------------------------------------------------------------------ detection
static void addEcubeBoard(FakeBus& bus, uint8_t mpuId = 0x68) {
  bus.add(0x68);
  bus.regs[0x68][0x75] = mpuId;
  bus.add(QMCP_ADDR);
  bus.regs[QMCP_ADDR][0x00] = QMCP_CHIP_ID;
  bus.add(BMP_ADDR);
  bus.regs[BMP_ADDR][0xD0] = BMP180_CHIP_ID;
}

void test_detect_ecube_board() {
  FakeBus bus;
  addEcubeBoard(bus);
  Detected d = detect(bus);
  TEST_ASSERT_TRUE(d.imu == Imu::Mpu);
  TEST_ASSERT_EQUAL_HEX8(0x68, d.imuAddr);
  TEST_ASSERT_TRUE(d.mag == Mag::Qmc5883p);
  TEST_ASSERT_TRUE(d.baro);
  TEST_ASSERT_FALSE(d.unknownMag);
  char s[160];
  describe(d, s, sizeof s);
  TEST_ASSERT_EQUAL_STRING("MPU(id=0x68)@0x68;QMC5883P@0x2C;BMP180@0x77;", s);
}

void test_detect_accepts_mpu_clone_0x98() {
  FakeBus bus;
  addEcubeBoard(bus, 0x98);
  TEST_ASSERT_TRUE(detect(bus).imu == Imu::Mpu);
}

void test_detect_reports_unknown_chip_at_0x2c() {
  FakeBus bus;
  bus.add(QMCP_ADDR);
  bus.regs[QMCP_ADDR][0x00] = 0x12;
  Detected d = detect(bus);
  TEST_ASSERT_TRUE(d.mag == Mag::None);
  TEST_ASSERT_TRUE(d.unknownMag);
  TEST_ASSERT_EQUAL_HEX8(0x2C, d.unknownMagAddr);
  TEST_ASSERT_EQUAL_HEX8(0x12, d.unknownMagId);
}

void test_detect_hmc_and_qmc5883l() {
  FakeBus a;
  a.add(HMC_ADDR);
  a.regs[HMC_ADDR][0x0A] = 'H';
  a.regs[HMC_ADDR][0x0B] = '4';
  a.regs[HMC_ADDR][0x0C] = '3';
  TEST_ASSERT_TRUE(detect(a).mag == Mag::Hmc5883l);

  FakeBus b;
  b.add(QMC_ADDR);
  b.regs[QMC_ADDR][0x0D] = 0xFF;
  TEST_ASSERT_TRUE(detect(b).mag == Mag::Qmc5883l);
}

void test_detect_adxl_only_and_unknown_baro() {
  FakeBus bus;
  bus.add(ADXL_ADDR);
  bus.regs[ADXL_ADDR][0x00] = 0xE5;
  bus.add(BMP_ADDR);
  bus.regs[BMP_ADDR][0xD0] = 0x58;  // BMP280
  Detected d = detect(bus);
  TEST_ASSERT_TRUE(d.imu == Imu::Adxl);
  TEST_ASSERT_FALSE(d.baro);
  TEST_ASSERT_TRUE(d.unknownBaro);
  TEST_ASSERT_EQUAL_HEX8(0x58, d.baroId);
}

void test_detect_empty_bus() {
  FakeBus bus;
  Detected d = detect(bus);
  TEST_ASSERT_TRUE(d.imu == Imu::None);
  TEST_ASSERT_TRUE(d.mag == Mag::None);
  TEST_ASSERT_FALSE(d.baro);
  char s[16];
  TEST_ASSERT_EQUAL(0, describe(d, s, sizeof s));
  TEST_ASSERT_EQUAL_STRING("", s);
}

// ------------------------------------------------------------------ decoders / drivers
void test_mpu_decode_scales() {
  uint8_t b[14] = {};
  b[0] = 0x20; b[1] = 0x00;    // ax = 8192 -> 1 g
  b[4] = 0xE0; b[5] = 0x00;    // az = -8192 -> -1 g
  b[8] = 0x02; b[9] = 0x8F;    // gx = 655 -> 10 dps
  b[12] = 0xFD; b[13] = 0x71;  // gz = -655 -> -10 dps
  float a[3], g[3];
  mpuDecode(b, a, g);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, a[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.0f, a[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 10.0f, g[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -10.0f, g[2]);
}

void test_mpu_rejects_blank_frames() {
  FakeBus bus;
  addEcubeBoard(bus);
  float a[3], g[3];
  TEST_ASSERT_FALSE(mpuRead(bus, 0x68, a, g));  // registers all 0x00
  memset(&bus.regs[0x68][0x3B], 0xFF, 14);
  TEST_ASSERT_FALSE(mpuRead(bus, 0x68, a, g));  // all 0xFF
  bus.regs[0x68][0x3B + 4] = 0x20;              // az = +1 g, rest noise-free but real
  bus.regs[0x68][0x3B + 5] = 0x00;
  TEST_ASSERT_TRUE(mpuRead(bus, 0x68, a, g));
}

void test_adxl_decode_little_endian() {
  uint8_t b[6] = {0x00, 0x01, 0x00, 0xFF, 0x80, 0x00};  // 256, -256, 128
  float a[3];
  adxlDecode(b, a);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.0f, a[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, a[2]);
}

void test_hmc_decode_axis_order_and_overflow() {
  // X = 1090 (1 Ga), Z = -545, Y = 109 ; register order X Z Y
  uint8_t b[6] = {0x04, 0x42, 0xFD, 0xDF, 0x00, 0x6D};
  float m[3];
  TEST_ASSERT_TRUE(hmcDecode(b, m));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0f, m[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 10.0f, m[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -50.0f, m[2]);
  uint8_t ovf[6] = {0xF0, 0x00, 0, 0, 0, 0};  // X = -4096
  TEST_ASSERT_FALSE(hmcDecode(ovf, m));
}

void test_qmc5883l_decode() {
  uint8_t b[6] = {0xB8, 0x0B, 0x48, 0xF4, 0x00, 0x00};  // 3000, -3000, 0
  float m[3];
  qmcDecode(b, m);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0f, m[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -100.0f, m[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, m[2]);
}

void test_qmc5883p_decode() {
  uint8_t b[6] = {0xA6, 0x0E, 0x5A, 0xF1, 0x53, 0x07};  // 3750, -3750, 1875
  float m[3];
  qmcpDecode(b, m);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0f, m[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -100.0f, m[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 50.0f, m[2]);
}

void test_qmc5883p_init_sequence_and_read_register() {
  FakeBus bus;
  addEcubeBoard(bus);
  TEST_ASSERT_TRUE(magInit(bus, Mag::Qmc5883p));
  TEST_ASSERT_EQUAL(3, bus.log.size());
  TEST_ASSERT_EQUAL_HEX8(0x29, bus.log[0].reg);
  TEST_ASSERT_EQUAL_HEX8(0x06, bus.log[0].val);
  TEST_ASSERT_EQUAL_HEX8(0x0B, bus.log[1].reg);
  TEST_ASSERT_EQUAL_HEX8(0x08, bus.log[1].val);
  TEST_ASSERT_EQUAL_HEX8(0x0A, bus.log[2].reg);
  TEST_ASSERT_EQUAL_HEX8(0xCD, bus.log[2].val);

  // data starts at 0x01 (0x00 is the chip id): must not be read as part of X
  const uint8_t data[6] = {0xA6, 0x0E, 0, 0, 0, 0};
  memcpy(&bus.regs[QMCP_ADDR][0x01], data, 6);
  float m[3];
  TEST_ASSERT_TRUE(magRead(bus, Mag::Qmc5883p, m));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0f, m[0]);
}

void test_mag_read_leaves_output_on_failure() {
  FakeBus bus;
  addEcubeBoard(bus);
  bus.failReads = true;
  float m[3] = {NAN, NAN, NAN};
  TEST_ASSERT_FALSE(magRead(bus, Mag::Qmc5883p, m));
  TEST_ASSERT_TRUE(isnan(m[0]) && isnan(m[1]) && isnan(m[2]));
}

void test_mpu_init_writes_expected_config() {
  FakeBus bus;
  addEcubeBoard(bus);
  TEST_ASSERT_TRUE(mpuInit(bus, 0x68));
  TEST_ASSERT_EQUAL_HEX8(0x01, bus.regs[0x68][0x6B]);
  TEST_ASSERT_EQUAL_HEX8(0x08, bus.regs[0x68][0x1B]);
  TEST_ASSERT_EQUAL_HEX8(0x08, bus.regs[0x68][0x1C]);
  TEST_ASSERT_FALSE(mpuInit(bus, 0x69));  // nobody there
}

// ------------------------------------------------------------------ gyro calibration
void test_gyro_cal_still_vs_moving() {
  GyroCal c;
  for (int i = 0; i < 400; i++) {
    float noise = (i % 2 ? 0.05f : -0.05f);
    float g[3] = {1.5f + noise, -0.7f - noise, 0.2f + noise};
    c.add(g);
  }
  float m[3];
  c.mean(m);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 1.5f, m[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -0.7f, m[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.2f, m[2]);
  TEST_ASSERT_TRUE(c.maxStd() < GYRO_STILL_MAX_STD_DPS);

  c.reset();
  for (int i = 0; i < 400; i++) {
    float g[3] = {20.0f * sinf(i * 0.05f), 0, 0};  // someone turning the board
    c.add(g);
  }
  TEST_ASSERT_TRUE(c.maxStd() > GYRO_STILL_MAX_STD_DPS);
}

// ------------------------------------------------------------------ DHT11
void test_dht_pulses_to_bytes() {
  uint16_t w[40];
  const uint8_t expect[5] = {0x37, 0x00, 0x18, 0x05, 0x54};
  for (int i = 0; i < 40; i++) w[i] = (expect[i / 8] & (0x80 >> (i % 8))) ? 70 : 27;
  uint8_t out[5];
  TEST_ASSERT_TRUE(dhtPulsesToBytes(w, out));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, out, 5);
  w[7] = 250;  // stretched pulse = corrupted read
  TEST_ASSERT_FALSE(dhtPulsesToBytes(w, out));
}

void test_dht11_decode() {
  const uint8_t ok[5] = {55, 0, 24, 5, 84};  // 55 %, 24.5 C
  float h, t;
  TEST_ASSERT_TRUE(dht11Decode(ok, &h, &t));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 55.0f, h);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 24.5f, t);

  const uint8_t neg[5] = {40, 0, 3, 0x82, (uint8_t)(40 + 3 + 0x82)};  // -3.2 C
  TEST_ASSERT_TRUE(dht11Decode(neg, &h, &t));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -3.2f, t);

  const uint8_t bad[5] = {55, 0, 24, 5, 85};
  TEST_ASSERT_FALSE(dht11Decode(bad, &h, &t));
}

// ------------------------------------------------------------------ telemetry
// The same line is parsed by viewer/tests/test_viewer.py (test_firmware_golden_line).
void test_format_sample_golden_line() {
  Sample s;
  sampleClear(s, 123456);
  s.acc[0] = 0.0123f; s.acc[1] = -0.5f; s.acc[2] = 1.0f;
  s.gyr[0] = 1.5f; s.gyr[1] = -2.25f; s.gyr[2] = 0.0f;
  s.mag[0] = 20.5f; s.mag[1] = -3.0f; s.mag[2] = -40.25f;
  s.pressHpa = 1013.25f; s.tempC = 24.5f; s.altM = -0.12f; s.humidityPct = 55.0f;
  s.state = 3;
  char line[200];
  formatSample(s, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING(
      "123456,0.0123,-0.5000,1.0000,1.500,-2.250,0.000,20.50,-3.00,-40.25,1013.25,24.50,-0.12,55.0,3",
      line);
}

void test_format_sample_missing_values_are_nan() {
  Sample s;
  sampleClear(s, 7);
  s.gyr[0] = -NAN;  // must still print "nan", never "-nan"
  char line[200];
  formatSample(s, line, sizeof line);
  TEST_ASSERT_EQUAL_STRING("7,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,0", line);
}

void test_format_sample_truncates_safely() {
  Sample s;
  sampleClear(s, 4294967295u);
  char small[12];
  int need = formatSample(s, small, sizeof small);
  TEST_ASSERT_TRUE(need > (int)sizeof small);
  TEST_ASSERT_EQUAL(sizeof small - 1, strlen(small));
}

void test_field_names_count_matches_line() {
  int words = 1;
  for (const char* p = FIELD_NAMES; *p; p++) words += (*p == ' ');
  Sample s;
  sampleClear(s, 0);
  char line[200];
  formatSample(s, line, sizeof line);
  int cols = 1;
  for (const char* p = line; *p; p++) cols += (*p == ',');
  TEST_ASSERT_EQUAL(words, cols);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_bmp_parse_calib_signedness);
  RUN_TEST(test_bmp_calib_invalid_when_bus_floats);
  RUN_TEST(test_bmp_compute_matches_datasheet_example);
  RUN_TEST(test_pressure_altitude);
  RUN_TEST(test_baro_sampler_non_blocking_cycle);
  RUN_TEST(test_baro_sampler_counts_errors);
  RUN_TEST(test_detect_ecube_board);
  RUN_TEST(test_detect_accepts_mpu_clone_0x98);
  RUN_TEST(test_detect_reports_unknown_chip_at_0x2c);
  RUN_TEST(test_detect_hmc_and_qmc5883l);
  RUN_TEST(test_detect_adxl_only_and_unknown_baro);
  RUN_TEST(test_detect_empty_bus);
  RUN_TEST(test_mpu_decode_scales);
  RUN_TEST(test_mpu_rejects_blank_frames);
  RUN_TEST(test_adxl_decode_little_endian);
  RUN_TEST(test_hmc_decode_axis_order_and_overflow);
  RUN_TEST(test_qmc5883l_decode);
  RUN_TEST(test_qmc5883p_decode);
  RUN_TEST(test_qmc5883p_init_sequence_and_read_register);
  RUN_TEST(test_mag_read_leaves_output_on_failure);
  RUN_TEST(test_mpu_init_writes_expected_config);
  RUN_TEST(test_gyro_cal_still_vs_moving);
  RUN_TEST(test_dht_pulses_to_bytes);
  RUN_TEST(test_dht11_decode);
  RUN_TEST(test_format_sample_golden_line);
  RUN_TEST(test_format_sample_missing_values_are_nan);
  RUN_TEST(test_format_sample_truncates_safely);
  RUN_TEST(test_field_names_count_matches_line);
  return UNITY_END();
}
