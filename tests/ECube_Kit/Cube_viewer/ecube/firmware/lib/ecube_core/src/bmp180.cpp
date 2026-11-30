#include "bmp180.h"

#include <math.h>

namespace ecube {

static inline uint16_t be16(const uint8_t* p) { return (uint16_t)((p[0] << 8) | p[1]); }

Bmp180Calib bmpParseCalib(const uint8_t c[22]) {
  Bmp180Calib k;
  k.ac1 = (int16_t)be16(c + 0);
  k.ac2 = (int16_t)be16(c + 2);
  k.ac3 = (int16_t)be16(c + 4);
  k.ac4 = be16(c + 6);
  k.ac5 = be16(c + 8);
  k.ac6 = be16(c + 10);
  k.b1 = (int16_t)be16(c + 12);
  k.b2 = (int16_t)be16(c + 14);
  k.mb = (int16_t)be16(c + 16);
  k.mc = (int16_t)be16(c + 18);
  k.md = (int16_t)be16(c + 20);
  return k;
}

bool bmpCalibValid(const uint8_t c[22]) {
  for (int i = 0; i < 22; i += 2) {
    uint16_t w = be16(c + i);
    if (w == 0x0000 || w == 0xFFFF) return false;
  }
  return true;
}

bool bmpCompute(const Bmp180Calib& cal, int32_t ut, int32_t up, uint8_t oss, int32_t* tempDeciC,
                int32_t* pressPa) {
  int32_t x1 = ((ut - (int32_t)cal.ac6) * (int32_t)cal.ac5) >> 15;
  if (x1 + cal.md == 0) return false;
  int32_t x2 = ((int32_t)cal.mc * 2048) / (x1 + cal.md);
  int32_t b5 = x1 + x2;
  *tempDeciC = (b5 + 8) >> 4;

  int32_t b6 = b5 - 4000;
  x1 = ((int32_t)cal.b2 * ((b6 * b6) >> 12)) >> 11;
  x2 = ((int32_t)cal.ac2 * b6) >> 11;
  int32_t x3 = x1 + x2;
  int32_t b3 = ((((int32_t)cal.ac1 * 4 + x3) << oss) + 2) / 4;
  x1 = ((int32_t)cal.ac3 * b6) >> 13;
  x2 = ((int32_t)cal.b1 * ((b6 * b6) >> 12)) >> 16;
  x3 = ((x1 + x2) + 2) >> 2;
  uint32_t b4 = ((uint32_t)cal.ac4 * (uint32_t)(x3 + 32768)) >> 15;
  if (b4 == 0) return false;
  uint32_t b7 = ((uint32_t)up - (uint32_t)b3) * (uint32_t)(50000 >> oss);
  int32_t p = (b7 < 0x80000000UL) ? (int32_t)((b7 * 2) / b4) : (int32_t)((b7 / b4) * 2);
  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3038) >> 16;
  x2 = (-7357 * p) >> 16;
  *pressPa = p + ((x1 + x2 + 3791) >> 4);
  return true;
}

float pressureAltitude(float p, float p0) {
  if (!(p > 0) || !(p0 > 0)) return NAN;
  return 44330.0f * (1.0f - powf(p / p0, 0.190295f));
}

// ------------------------------------------------------------------ sampler
// Max conversion times from the datasheet (4.5 / 7.5 / 13.5 / 25.5 ms), rounded up.
static const uint8_t PRESS_WAIT_MS[4] = {5, 8, 14, 26};
static const uint8_t TEMP_WAIT_MS = 5;

BaroSampler::BaroSampler(uint8_t oss, uint32_t periodMs, uint8_t refSamples)
    : oss_(oss > 3 ? 3 : oss), periodMs_(periodMs), refSamples_(refSamples ? refSamples : 1),
      pressHpa_(NAN), tempC_(NAN), altM_(NAN) {}

bool BaroSampler::begin(I2CBus& bus) {
  uint8_t c[22];
  if (!bus.read(0x77, 0xAA, c, 22) || !bmpCalibValid(c)) return false;
  cal_ = bmpParseCalib(c);
  return true;
}

bool BaroSampler::step(I2CBus& bus, uint32_t now) {
  switch (state_) {
    case Idle:
      if (!started_ || now - tStart_ >= periodMs_) {
        started_ = true;
        tStart_ = tConv_ = now;
        if (bus.write(0x77, 0xF4, 0x2E)) state_ = WaitTemp;
        else errors_++;
      }
      return false;

    case WaitTemp: {
      if (now - tConv_ < TEMP_WAIT_MS) return false;
      uint8_t b[2];
      if (!bus.read(0x77, 0xF6, b, 2) || !bus.write(0x77, 0xF4, (uint8_t)(0x34 + (oss_ << 6)))) {
        errors_++;
        state_ = Idle;
        return false;
      }
      ut_ = be16(b);
      tConv_ = now;
      state_ = WaitPress;
      return false;
    }

    case WaitPress: {
      if (now - tConv_ < PRESS_WAIT_MS[oss_]) return false;
      state_ = Idle;
      uint8_t b[3];
      if (!bus.read(0x77, 0xF6, b, 3)) {
        errors_++;
        return false;
      }
      int32_t up = (((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2]) >> (8 - oss_);
      int32_t t10, p;
      if (!bmpCompute(cal_, ut_, up, oss_, &t10, &p)) {
        errors_++;
        return false;
      }
      tempC_ = t10 / 10.0f;
      pressHpa_ = p / 100.0f;
      if (refCount_ < refSamples_) {  // reference = mean of the first readings after boot
        p0Pa_ = (p0Pa_ * refCount_ + (float)p) / (refCount_ + 1);
        refCount_++;
      }
      altM_ = pressureAltitude((float)p, p0Pa_);
      return true;
    }
  }
  return false;
}

}  // namespace ecube
