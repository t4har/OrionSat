// Sensor detection, register-level drivers and raw-byte decoders for the E-Cube.
//
//   accel+gyro  : MPU6050 / MPU6500 / MPU9250 / MPU9255 and common clones (0x68 / 0x69)
//   accel only  : ADXL345 (0x53)
//   magnetometer: HMC5883L (0x1E), QMC5883L (0x0D), QMC5883P (0x2C)
//   barometer   : BMP180 (0x77), see bmp180.h
//
// Units out of every decoder: acceleration in g, angular rate in deg/s, magnetic field in uT.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "i2c_bus.h"

namespace ecube {

constexpr uint8_t MPU_ADDR_LO = 0x68;
constexpr uint8_t MPU_ADDR_HI = 0x69;
constexpr uint8_t ADXL_ADDR = 0x53;
constexpr uint8_t HMC_ADDR = 0x1E;
constexpr uint8_t QMC_ADDR = 0x0D;   // QMC5883L
constexpr uint8_t QMCP_ADDR = 0x2C;  // QMC5883P (the GY-271 on the E-Cube board answers here)
constexpr uint8_t BMP_ADDR = 0x77;

constexpr uint8_t QMCP_CHIP_ID = 0x80;  // register 0x00
constexpr uint8_t BMP180_CHIP_ID = 0x55;

enum class Imu : uint8_t { None, Mpu, Adxl };
enum class Mag : uint8_t { None, Hmc5883l, Qmc5883l, Qmc5883p };

struct Detected {
  Imu imu = Imu::None;
  uint8_t imuAddr = 0;
  uint8_t imuId = 0;
  Mag mag = Mag::None;
  bool baro = false;
  // Something answered at a known address but its chip id was not recognised.
  // Reported in the boot log so an unexpected part is visible instead of silently ignored.
  bool unknownMag = false;
  uint8_t unknownMagAddr = 0;
  uint8_t unknownMagId = 0;
  bool unknownBaro = false;
  uint8_t baroId = 0;
};

bool isMpuWhoAmI(uint8_t id);
Detected detect(I2CBus& bus);
// "MPU(id=0x68)@0x68;QMC5883P@0x2C;BMP180@0x77;" -> returns length written
size_t describe(const Detected& d, char* out, size_t n);
const char* magName(Mag m);

// ------------------------------------------------------------------ decoders (pure)
constexpr float MPU_ACC_LSB_PER_G = 8192.0f;   // +-4 g
constexpr float MPU_GYR_LSB_PER_DPS = 65.5f;   // +-500 dps
constexpr float ADXL_LSB_PER_G = 256.0f;       // full resolution
constexpr float HMC_LSB_PER_GAUSS = 1090.0f;   // +-1.3 Ga
constexpr float QMC_LSB_PER_GAUSS = 3000.0f;   // QMC5883L, +-8 G
constexpr float QMCP_LSB_PER_GAUSS = 3750.0f;  // QMC5883P, +-8 G
constexpr float UT_PER_GAUSS = 100.0f;

// false for all-0x00 / all-0xFF frames (not a real measurement; would look like free fall)
bool mpuFrameValid(const uint8_t b[14]);
// b = 14 bytes from MPU register 0x3B (accel, temp, gyro; big-endian)
void mpuDecode(const uint8_t b[14], float acc[3], float gyr[3]);
// b = 6 bytes from ADXL345 register 0x32 (little-endian)
void adxlDecode(const uint8_t b[6], float acc[3]);
// b = 6 bytes from HMC5883L register 0x03 (big-endian, order X Z Y); false on overflow
bool hmcDecode(const uint8_t b[6], float m[3]);
// b = 6 bytes from QMC5883L register 0x00 (little-endian X Y Z)
void qmcDecode(const uint8_t b[6], float m[3]);
// b = 6 bytes from QMC5883P register 0x01 (little-endian X Y Z)
void qmcpDecode(const uint8_t b[6], float m[3]);

// ------------------------------------------------------------------ drivers
bool mpuInit(I2CBus& bus, uint8_t addr);
bool mpuRead(I2CBus& bus, uint8_t addr, float acc[3], float gyr[3]);  // no bias removed
bool adxlInit(I2CBus& bus);
bool adxlRead(I2CBus& bus, float acc[3]);
bool magInit(I2CBus& bus, Mag type);
bool magRead(I2CBus& bus, Mag type, float m[3]);  // leaves m untouched on failure

// ------------------------------------------------------------------ gyro bias calibration
// Accumulates samples while the board should be still; the spread tells whether it was.
class GyroCal {
 public:
  void reset();
  void add(const float g[3]);
  size_t count() const { return n_; }
  void mean(float out[3]) const;
  float maxStd() const;  // largest per-axis standard deviation, deg/s
 private:
  double s_[3] = {0, 0, 0};
  double ss_[3] = {0, 0, 0};
  size_t n_ = 0;
};

// A still MPU6050 at DLPF 44 Hz shows ~0.05-0.1 deg/s of noise; hand tremor shows several.
constexpr float GYRO_STILL_MAX_STD_DPS = 1.0f;

}  // namespace ecube
