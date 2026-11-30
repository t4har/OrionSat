#include "telemetry.h"

#include <math.h>
#include <stdio.h>

namespace ecube {

const char* const FIELD_NAMES = "t_ms ax ay az gx gy gz mx my mz pres temp alt hum state";

void sampleClear(Sample& s, uint32_t tMs) {
  s.tMs = tMs;
  for (int i = 0; i < 3; i++) s.acc[i] = s.gyr[i] = s.mag[i] = NAN;
  s.pressHpa = s.tempC = s.altM = s.humidityPct = NAN;
  s.state = 0;
}

// Appends ",<value>" with a fixed number of decimals, or ",nan".
// Writing "nan" ourselves avoids "-nan" from some printf implementations.
static int putVal(char* out, size_t n, float v, int decimals) {
  if (isnan(v)) return snprintf(out, n, ",nan");
  return snprintf(out, n, ",%.*f", decimals, (double)v);
}

int formatSample(const Sample& s, char* out, size_t n) {
  size_t k = 0;
  int total = 0;
  auto add = [&](int w) {
    if (w < 0) return;
    total += w;
    k = (size_t)total < n ? (size_t)total : (n ? n - 1 : 0);
  };
  add(snprintf(out, n, "%lu", (unsigned long)s.tMs));
  for (int i = 0; i < 3; i++) add(putVal(out + k, n - k, s.acc[i], 4));
  for (int i = 0; i < 3; i++) add(putVal(out + k, n - k, s.gyr[i], 3));
  for (int i = 0; i < 3; i++) add(putVal(out + k, n - k, s.mag[i], 2));
  add(putVal(out + k, n - k, s.pressHpa, 2));
  add(putVal(out + k, n - k, s.tempC, 2));
  add(putVal(out + k, n - k, s.altM, 2));
  add(putVal(out + k, n - k, s.humidityPct, 1));
  add(snprintf(out + k, n - k, ",%u", (unsigned)s.state));
  return total;
}

}  // namespace ecube
