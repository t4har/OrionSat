#include "blackbox.h"

#include <stdio.h>
#include <string.h>

#include "recovery.h"

namespace ecube {

const char* logEventName(LogEvent e) {
  switch (e) {
    case LogEvent::Mission: return "mission";
    case LogEvent::I2cRecovery: return "i2c-recovery";
    case LogEvent::Sensors: return "sensors";
    case LogEvent::SafeMode: return "safe-mode";
    case LogEvent::Command: return "command";
    case LogEvent::Note: return "note";
  }
  return "?";
}

uint8_t crc8(const uint8_t* p, size_t n) {  // CRC-8/ATM, poly 0x07
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

namespace {
struct Writer {
  uint8_t* out;
  size_t n = 3;
  void u8(uint8_t v) { out[n++] = v; }
  void u32(uint32_t v) {
    memcpy(out + n, &v, 4);
    n += 4;
  }
  void f32(float v) {
    memcpy(out + n, &v, 4);
    n += 4;
  }
  size_t finish(BbType t) {
    out[0] = BB_MAGIC;
    out[1] = (uint8_t)t;
    out[2] = (uint8_t)(n - 3);
    out[n] = crc8(out + 1, n - 1);
    return n + 1;
  }
};
struct Reader {
  const uint8_t* p;
  size_t n = 0;
  uint8_t u8() { return p[n++]; }
  uint32_t u32() {
    uint32_t v;
    memcpy(&v, p + n, 4);
    n += 4;
    return v;
  }
  float f32() {
    float v;
    memcpy(&v, p + n, 4);
    n += 4;
    return v;
  }
};
const size_t BOOT_LEN = 15, SAMPLE_LEN = 57, EVENT_MIN_LEN = 10;
}  // namespace

size_t bbEncodeBoot(const BbBoot& b, uint8_t* out) {
  Writer w{out};
  w.u32(b.tMs);
  w.u32(b.bootCount);
  w.u32(b.buildId);
  w.u8(b.resetKind);
  w.u8(b.safeMode);
  w.u8(b.crashStreak);
  return w.finish(BbType::Boot);
}

size_t bbEncodeSample(const Sample& s, uint8_t* out) {
  Writer w{out};
  w.u32(s.tMs);
  for (int i = 0; i < 3; i++) w.f32(s.acc[i]);
  for (int i = 0; i < 3; i++) w.f32(s.gyr[i]);
  for (int i = 0; i < 3; i++) w.f32(s.mag[i]);
  w.f32(s.pressHpa);
  w.f32(s.tempC);
  w.f32(s.altM);
  w.f32(s.humidityPct);
  w.u8(s.state);
  return w.finish(BbType::Sample);
}

size_t bbEncodeEvent(uint32_t tMs, LogEvent code, MissionState st, int32_t arg, const char* text, uint8_t* out) {
  Writer w{out};
  w.u32(tMs);
  w.u8((uint8_t)code);
  w.u8((uint8_t)st);
  w.u32((uint32_t)arg);
  size_t tl = text ? strlen(text) : 0;
  if (tl > BB_MAX_TEXT) tl = BB_MAX_TEXT;
  memcpy(out + w.n, text, tl);
  w.n += tl;
  return w.finish(BbType::Event);
}

static bool decodePayload(uint8_t type, const uint8_t* p, size_t len, BbRecord* r) {
  Reader rd{p};
  switch ((BbType)type) {
    case BbType::Boot:
      if (len != BOOT_LEN) return false;
      r->type = BbType::Boot;
      r->boot.tMs = rd.u32();
      r->boot.bootCount = rd.u32();
      r->boot.buildId = rd.u32();
      r->boot.resetKind = rd.u8();
      r->boot.safeMode = rd.u8();
      r->boot.crashStreak = rd.u8();
      return true;
    case BbType::Sample: {
      if (len != SAMPLE_LEN) return false;
      r->type = BbType::Sample;
      Sample& s = r->sample;
      s.tMs = rd.u32();
      for (int i = 0; i < 3; i++) s.acc[i] = rd.f32();
      for (int i = 0; i < 3; i++) s.gyr[i] = rd.f32();
      for (int i = 0; i < 3; i++) s.mag[i] = rd.f32();
      s.pressHpa = rd.f32();
      s.tempC = rd.f32();
      s.altM = rd.f32();
      s.humidityPct = rd.f32();
      s.state = rd.u8();
      return true;
    }
    case BbType::Event: {
      if (len < EVENT_MIN_LEN || len > EVENT_MIN_LEN + BB_MAX_TEXT) return false;
      r->type = BbType::Event;
      BbEvent& e = r->event;
      e.tMs = rd.u32();
      e.code = rd.u8();
      e.state = rd.u8();
      e.arg = (int32_t)rd.u32();
      size_t tl = len - EVENT_MIN_LEN;
      memcpy(e.text, p + rd.n, tl);
      e.text[tl] = 0;
      return true;
    }
  }
  return false;
}

bool bbNext(const uint8_t* buf, size_t len, size_t* pos, BbRecord* rec, uint32_t* skipped) {
  size_t i = *pos;
  while (i < len) {
    if (buf[i] != BB_MAGIC) {
      i++;
      (*skipped)++;
      continue;
    }
    size_t plen = i + 2 < len ? buf[i + 2] : 0;
    // A record that runs past the end (power lost mid-write) or fails its CRC is
    // skipped one byte at a time, so a stray 0xA5 can never hide the records after it.
    bool fits = i + 3 + plen + 1 <= len;
    if (fits && crc8(buf + i + 1, plen + 2) == buf[i + 3 + plen] &&
        decodePayload(buf[i + 1], buf + i + 3, plen, rec)) {
      *pos = i + 3 + plen + 1;
      return true;
    }
    i++;  // not a real record start: resync on the next magic byte
    (*skipped)++;
  }
  *pos = i;
  return false;
}

int bbFormat(const BbRecord& r, char* out, size_t n) {
  switch (r.type) {
    case BbType::Sample: {
      int k = snprintf(out, n, "S,");
      if (k < 0 || (size_t)k >= n) return k;
      return k + formatSample(r.sample, out + k, n - k);
    }
    case BbType::Event: {
      const BbEvent& e = r.event;
      const char* what = e.code == (uint8_t)LogEvent::Mission ? missionEventName((MissionEvent)e.arg)
                                                              : logEventName((LogEvent)e.code);
      return snprintf(out, n, "E,%lu,%s,%s,%ld,%s", (unsigned long)e.tMs, what,
                      missionStateName((MissionState)e.state), (long)e.arg, e.text);
    }
    case BbType::Boot:
      return snprintf(out, n, "B,%lu,%lu,%s,%u,%u,%08lX", (unsigned long)r.boot.tMs,
                      (unsigned long)r.boot.bootCount, resetKindName((ResetKind)r.boot.resetKind),
                      r.boot.safeMode, r.boot.crashStreak, (unsigned long)r.boot.buildId);
  }
  return 0;
}

uint16_t bbSampleIntervalMs(MissionState s) {
  switch (s) {
    case MissionState::Safe: return 500;      // 2 Hz on the bench
    case MissionState::Armed: return 100;     // 10 Hz while waiting
    case MissionState::Lifted: return 0;      // full rate: the drop can start any moment
    case MissionState::Deployed: return 0;    // full rate during the descent
    case MissionState::Landed: return 1000;   // 1 Hz until someone picks it up
  }
  return 500;
}

}  // namespace ecube
