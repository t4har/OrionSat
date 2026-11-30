// BMP180 pressure / temperature: calibration parsing, the datasheet integer
// compensation, relative altitude, and a non-blocking sampler (state machine driven by
// a millisecond clock, so the 100 Hz IMU loop never waits for a conversion).
#pragma once
#include <stdint.h>

#include "i2c_bus.h"

namespace ecube {

struct Bmp180Calib {
  int16_t ac1, ac2, ac3;
  uint16_t ac4, ac5, ac6;
  int16_t b1, b2, mb, mc, md;
};

// c = 22 bytes read from register 0xAA (big-endian)
Bmp180Calib bmpParseCalib(const uint8_t c[22]);
// false if any word is 0x0000 or 0xFFFF (bus problem / not a BMP180)
bool bmpCalibValid(const uint8_t c[22]);
// Datasheet algorithm. ut = raw temperature, up = raw pressure already shifted by (8 - oss).
// Outputs temperature in 0.1 C and pressure in Pa. False if the inputs would divide by zero.
bool bmpCompute(const Bmp180Calib& cal, int32_t ut, int32_t up, uint8_t oss, int32_t* tempDeciC,
                int32_t* pressPa);
// International barometric formula, metres above the reference pressure p0 (same units as p).
float pressureAltitude(float p, float p0);

class BaroSampler {
 public:
  explicit BaroSampler(uint8_t oss = 1, uint32_t periodMs = 200, uint8_t refSamples = 10);
  bool begin(I2CBus& bus);  // reads and validates the calibration
  // Call often. Returns true when a new pressure sample has just been computed.
  bool step(I2CBus& bus, uint32_t nowMs);

  float pressureHpa() const { return pressHpa_; }
  float tempC() const { return tempC_; }
  float altitudeM() const { return altM_; }
  uint32_t errors() const { return errors_; }
  // Reference pressure for altitude 0 (Pa); 0 until the first sample.
  float referencePa() const { return p0Pa_; }
  // Use a saved reference instead of averaging the first readings (resume after a reset
  // in flight: the boot pressure is not the ground pressure any more).
  void setReferencePa(float p0) {
    if (p0 > 0) {
      p0Pa_ = p0;
      refCount_ = refSamples_;
    }
  }

 private:
  enum State : uint8_t { Idle, WaitTemp, WaitPress };
  Bmp180Calib cal_{};
  uint8_t oss_;
  uint32_t periodMs_;
  uint8_t refSamples_;
  State state_ = Idle;
  bool started_ = false;
  uint32_t tStart_ = 0;   // start of the current cycle
  uint32_t tConv_ = 0;    // start of the current conversion
  int32_t ut_ = 0;
  float p0Pa_ = 0;
  uint8_t refCount_ = 0;
  float pressHpa_, tempC_, altM_;
  uint32_t errors_ = 0;
};

}  // namespace ecube
