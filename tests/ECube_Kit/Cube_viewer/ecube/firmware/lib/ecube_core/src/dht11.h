// DHT11 humidity / temperature: the pure decoding half. The timing-critical pin
// handling lives in src/main.cpp (it needs Arduino/FreeRTOS); it measures the 40 high
// pulses and hands them to dhtPulsesToBytes().
#pragma once
#include <stdint.h>

namespace ecube {

// A '0' bit is a ~26-28 us high pulse, a '1' bit ~70 us.
constexpr uint16_t DHT_BIT_THRESHOLD_US = 48;
constexpr uint16_t DHT_PULSE_MIN_US = 10;
constexpr uint16_t DHT_PULSE_MAX_US = 100;

// highUs = 40 measured high-pulse widths, MSB first. False if any pulse is implausible.
bool dhtPulsesToBytes(const uint16_t highUs[40], uint8_t out[5]);
// d = humidity int, humidity dec, temp int, temp dec (bit 7 = negative), checksum.
// False on checksum mismatch or out-of-range values.
bool dht11Decode(const uint8_t d[5], float* humidityPct, float* tempC);

}  // namespace ecube
