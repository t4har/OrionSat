// Minimal I2C interface. The firmware implements it with Arduino Wire; the native
// unit tests implement it with a fake register map, so every driver in this library
// can be tested without hardware.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ecube {

class I2CBus {
 public:
  virtual ~I2CBus() = default;
  // true if a device ACKs its address
  virtual bool present(uint8_t addr) = 0;
  // write one register; false on NACK / bus error
  virtual bool write(uint8_t addr, uint8_t reg, uint8_t val) = 0;
  // read n consecutive registers starting at reg; false on NACK / short read
  virtual bool read(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) = 0;

  uint8_t read8(uint8_t addr, uint8_t reg, uint8_t fallback = 0xFF) {
    uint8_t v = fallback;
    return read(addr, reg, &v, 1) ? v : fallback;
  }
};

}  // namespace ecube
