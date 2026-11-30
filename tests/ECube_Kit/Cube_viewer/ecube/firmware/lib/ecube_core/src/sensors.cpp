#include "sensors.h"

#include <math.h>
#include <stdio.h>

namespace ecube {

static inline int16_t be16s(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }
static inline int16_t le16s(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }

// ------------------------------------------------------------------ detection
bool isMpuWhoAmI(uint8_t id) {
  switch (id) {
    case 0x68:  // MPU6050
    case 0x70:  // MPU6500
    case 0x71:  // MPU9250
    case 0x72:  // MPU6050 clone variant
    case 0x73:  // MPU9255
    case 0x98:  // clone seen on GY-521 boards (accepted by the old sensor_readings driver)
      return true;
    default:
      return false;
  }
}

Detected detect(I2CBus& bus) {
  Detected d;

  for (uint8_t a = MPU_ADDR_LO; a <= MPU_ADDR_HI && d.imu == Imu::None; a++) {
    if (!bus.present(a)) continue;
    uint8_t id = bus.read8(a, 0x75);
    if (isMpuWhoAmI(id)) {
      d.imu = Imu::Mpu;
      d.imuAddr = a;
      d.imuId = id;
    }
  }
  if (d.imu == Imu::None && bus.present(ADXL_ADDR) && bus.read8(ADXL_ADDR, 0x00) == 0xE5) {
    d.imu = Imu::Adxl;
    d.imuAddr = ADXL_ADDR;
    d.imuId = 0xE5;
  }

  if (bus.present(HMC_ADDR) && bus.read8(HMC_ADDR, 0x0A) == 'H' && bus.read8(HMC_ADDR, 0x0B) == '4' &&
      bus.read8(HMC_ADDR, 0x0C) == '3') {
    d.mag = Mag::Hmc5883l;
  } else if (bus.present(QMCP_ADDR)) {
    uint8_t id = bus.read8(QMCP_ADDR, 0x00);
    if (id == QMCP_CHIP_ID) {
      d.mag = Mag::Qmc5883p;
    } else {
      d.unknownMag = true;
      d.unknownMagAddr = QMCP_ADDR;
      d.unknownMagId = id;
    }
  }
  if (d.mag == Mag::None && bus.present(QMC_ADDR)) {
    if (bus.read8(QMC_ADDR, 0x0D) == 0xFF) {
      d.mag = Mag::Qmc5883l;
      d.unknownMag = false;
    } else if (!d.unknownMag) {
      d.unknownMag = true;
      d.unknownMagAddr = QMC_ADDR;
      d.unknownMagId = bus.read8(QMC_ADDR, 0x0D);
    }
  }

  if (bus.present(BMP_ADDR)) {
    d.baroId = bus.read8(BMP_ADDR, 0xD0);
    if (d.baroId == BMP180_CHIP_ID) d.baro = true;
    else d.unknownBaro = true;
  }
  return d;
}

const char* magName(Mag m) {
  switch (m) {
    case Mag::Hmc5883l: return "HMC5883L";
    case Mag::Qmc5883l: return "QMC5883L";
    case Mag::Qmc5883p: return "QMC5883P";
    default: return "none";
  }
}

static uint8_t magAddr(Mag m) {
  switch (m) {
    case Mag::Hmc5883l: return HMC_ADDR;
    case Mag::Qmc5883l: return QMC_ADDR;
    case Mag::Qmc5883p: return QMCP_ADDR;
    default: return 0;
  }
}

size_t describe(const Detected& d, char* out, size_t n) {
  if (n == 0) return 0;
  size_t k = 0;
  auto add = [&](int w) {
    if (w > 0) k += (size_t)w;
    if (k >= n) k = n - 1;
  };
  out[0] = 0;
  if (d.imu == Imu::Mpu) add(snprintf(out + k, n - k, "MPU(id=0x%02X)@0x%02X;", d.imuId, d.imuAddr));
  if (d.imu == Imu::Adxl) add(snprintf(out + k, n - k, "ADXL345@0x%02X;", ADXL_ADDR));
  if (d.mag != Mag::None) add(snprintf(out + k, n - k, "%s@0x%02X;", magName(d.mag), magAddr(d.mag)));
  if (d.baro) add(snprintf(out + k, n - k, "BMP180@0x%02X;", BMP_ADDR));
  return k;
}

// ------------------------------------------------------------------ decoders
void mpuDecode(const uint8_t b[14], float acc[3], float gyr[3]) {
  for (int i = 0; i < 3; i++) {
    acc[i] = be16s(b + 2 * i) / MPU_ACC_LSB_PER_G;
    gyr[i] = be16s(b + 8 + 2 * i) / MPU_GYR_LSB_PER_DPS;  // bytes 6-7 are the die temperature
  }
}

void adxlDecode(const uint8_t b[6], float acc[3]) {
  for (int i = 0; i < 3; i++) acc[i] = le16s(b + 2 * i) / ADXL_LSB_PER_G;
}

bool hmcDecode(const uint8_t b[6], float m[3]) {
  int16_t x = be16s(b), z = be16s(b + 2), y = be16s(b + 4);  // register order is X, Z, Y
  if (x == -4096 || y == -4096 || z == -4096) return false;   // overflow marker
  const float k = UT_PER_GAUSS / HMC_LSB_PER_GAUSS;
  m[0] = x * k;
  m[1] = y * k;
  m[2] = z * k;
  return true;
}

void qmcDecode(const uint8_t b[6], float m[3]) {
  const float k = UT_PER_GAUSS / QMC_LSB_PER_GAUSS;
  for (int i = 0; i < 3; i++) m[i] = le16s(b + 2 * i) * k;
}

void qmcpDecode(const uint8_t b[6], float m[3]) {
  const float k = UT_PER_GAUSS / QMCP_LSB_PER_GAUSS;
  for (int i = 0; i < 3; i++) m[i] = le16s(b + 2 * i) * k;
}

// ------------------------------------------------------------------ drivers
bool mpuInit(I2CBus& bus, uint8_t addr) {
  bool ok = true;
  ok &= bus.write(addr, 0x6B, 0x01);  // wake, PLL clock
  ok &= bus.write(addr, 0x1A, 0x03);  // DLPF ~44 Hz
  ok &= bus.write(addr, 0x1B, 0x08);  // gyro  +-500 dps
  ok &= bus.write(addr, 0x1C, 0x08);  // accel +-4 g
  return ok;
}

bool mpuFrameValid(const uint8_t b[14]) {
  // All 0x00 (sensor still waking up / bus held low) or all 0xFF (bus floating) decodes to
  // ~0 g, which the parachute logic would read as free fall. A real reading always has noise.
  bool all00 = true, allFF = true;
  for (int i = 0; i < 14; i++) {
    all00 &= b[i] == 0x00;
    allFF &= b[i] == 0xFF;
  }
  return !all00 && !allFF;
}

bool mpuRead(I2CBus& bus, uint8_t addr, float acc[3], float gyr[3]) {
  uint8_t b[14];
  if (!bus.read(addr, 0x3B, b, 14) || !mpuFrameValid(b)) return false;
  mpuDecode(b, acc, gyr);
  return true;
}

bool adxlInit(I2CBus& bus) {
  bool ok = true;
  ok &= bus.write(ADXL_ADDR, 0x2C, 0x0A);  // 100 Hz
  ok &= bus.write(ADXL_ADDR, 0x31, 0x08);  // full resolution, +-2 g
  ok &= bus.write(ADXL_ADDR, 0x2D, 0x08);  // measure
  return ok;
}

bool adxlRead(I2CBus& bus, float acc[3]) {
  uint8_t b[6];
  if (!bus.read(ADXL_ADDR, 0x32, b, 6)) return false;
  adxlDecode(b, acc);
  return true;
}

bool magInit(I2CBus& bus, Mag type) {
  bool ok = true;
  switch (type) {
    case Mag::Hmc5883l:
      ok &= bus.write(HMC_ADDR, 0x00, 0x78);  // 8x average, 75 Hz
      ok &= bus.write(HMC_ADDR, 0x01, 0x20);  // +-1.3 Ga
      ok &= bus.write(HMC_ADDR, 0x02, 0x00);  // continuous
      return ok;
    case Mag::Qmc5883l:
      ok &= bus.write(QMC_ADDR, 0x0A, 0x80);  // soft reset
      ok &= bus.write(QMC_ADDR, 0x0B, 0x01);  // set/reset period
      ok &= bus.write(QMC_ADDR, 0x09, 0x1D);  // OSR 512, +-8 G, 100 Hz, continuous
      return ok;
    case Mag::Qmc5883p:
      // Init sequence from the QST QMC5883P datasheet example.
      // NOT YET VERIFIED ON THE E-CUBE BOARD: check on hardware (see CHANGELOG).
      ok &= bus.write(QMCP_ADDR, 0x29, 0x06);  // axis sign definition (datasheet value)
      ok &= bus.write(QMCP_ADDR, 0x0B, 0x08);  // CTRL2: set/reset on, range +-8 G
      ok &= bus.write(QMCP_ADDR, 0x0A, 0xCD);  // CTRL1: normal mode, ODR 200 Hz, OSR1=8, OSR2=8
      return ok;
    default:
      return false;
  }
}

bool magRead(I2CBus& bus, Mag type, float m[3]) {
  uint8_t b[6];
  float tmp[3];
  switch (type) {
    case Mag::Hmc5883l:
      if (!bus.read(HMC_ADDR, 0x03, b, 6) || !hmcDecode(b, tmp)) return false;
      break;
    case Mag::Qmc5883l:
      if (!bus.read(QMC_ADDR, 0x00, b, 6)) return false;
      qmcDecode(b, tmp);
      break;
    case Mag::Qmc5883p:
      if (!bus.read(QMCP_ADDR, 0x01, b, 6)) return false;
      qmcpDecode(b, tmp);
      break;
    default:
      return false;
  }
  m[0] = tmp[0];
  m[1] = tmp[1];
  m[2] = tmp[2];
  return true;
}

// ------------------------------------------------------------------ gyro calibration
void GyroCal::reset() {
  for (int i = 0; i < 3; i++) s_[i] = ss_[i] = 0;
  n_ = 0;
}

void GyroCal::add(const float g[3]) {
  for (int i = 0; i < 3; i++) {
    s_[i] += g[i];
    ss_[i] += (double)g[i] * g[i];
  }
  n_++;
}

void GyroCal::mean(float out[3]) const {
  for (int i = 0; i < 3; i++) out[i] = n_ ? (float)(s_[i] / n_) : 0.0f;
}

float GyroCal::maxStd() const {
  if (n_ < 2) return 0.0f;
  double worst = 0;
  for (int i = 0; i < 3; i++) {
    double m = s_[i] / n_;
    double var = ss_[i] / n_ - m * m;
    if (var > worst) worst = var;
  }
  return (float)sqrt(worst);
}

}  // namespace ecube
