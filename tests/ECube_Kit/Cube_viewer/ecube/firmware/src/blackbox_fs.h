// Black box on the ESP32's internal flash (LittleFS, "spiffs" partition, ~1.4 MB).
//
// The 100 Hz loop only queues records (never blocks): a writer task on core 0 does the
// flash writes, because a flash sector erase can stall for tens of milliseconds and the
// parachute logic must never wait for it.
//
// Files: /bb/NNNNN.bin, a new one per boot and every 64 KB. When the partition is 85 %
// full the oldest file is deleted, so the newest flights are always kept.
#pragma once
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

namespace bbfs {

bool begin();                                   // mount (formats on first use), start the writer
bool active();
bool push(const uint8_t* rec, size_t n);        // false if the queue was full (record dropped)
void flushSoon();                               // ask the writer to flush now (after events)
uint32_t dropped();
uint32_t currentFile();
size_t usedBytes();
size_t totalBytes();

// Maintenance: pause the writer while reading. Only call when not flying.
void list(Print& out);                          // "!F,<n>,<bytes>" lines + "!LIST,..."
bool dump(int32_t index, Print& out);           // "!S/!E/!B,..." lines + "!END,..."
void eraseAll(Print& out);

}  // namespace bbfs
