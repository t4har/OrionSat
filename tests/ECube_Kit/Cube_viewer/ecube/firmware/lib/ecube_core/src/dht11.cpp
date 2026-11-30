#include "dht11.h"

namespace ecube {

bool dhtPulsesToBytes(const uint16_t highUs[40], uint8_t out[5]) {
  for (int i = 0; i < 5; i++) out[i] = 0;
  for (int i = 0; i < 40; i++) {
    uint16_t w = highUs[i];
    if (w < DHT_PULSE_MIN_US || w > DHT_PULSE_MAX_US) return false;
    if (w > DHT_BIT_THRESHOLD_US) out[i / 8] |= (uint8_t)(0x80 >> (i % 8));
  }
  return true;
}

bool dht11Decode(const uint8_t d[5], float* humidityPct, float* tempC) {
  if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return false;
  float h = d[0] + d[1] * 0.1f;
  float t = d[2] + (d[3] & 0x7F) * 0.1f;
  if (d[3] & 0x80) t = -t;
  if (h > 100.0f || t < -40.0f || t > 80.0f) return false;
  *humidityPct = h;
  *tempC = t;
  return true;
}

}  // namespace ecube
