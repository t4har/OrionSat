// The serial line format shared with viewer/ecube_viewer.py.
//
//   t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum,state
//
// state = MissionState (0 SAFE, 1 ARMED, 2 LIFTED, 3 DEPLOYED, 4 LANDED).
//
// Missing values are written as "nan". The firmware also prints "# fields <names>"
// at boot and every few seconds, and the viewer adopts the field list from it.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ecube {

extern const char* const FIELD_NAMES;  // space separated, for the "# fields" line

struct Sample {
  uint32_t tMs;
  float acc[3];   // g
  float gyr[3];   // deg/s, bias removed
  float mag[3];   // uT
  float pressHpa;
  float tempC;
  float altM;     // relative to the pressure at boot
  float humidityPct;
  uint8_t state;  // MissionState
};

void sampleClear(Sample& s, uint32_t tMs);  // every value NaN
// Writes one CSV line without the newline. Returns the length, like snprintf.
int formatSample(const Sample& s, char* out, size_t n);

}  // namespace ecube
