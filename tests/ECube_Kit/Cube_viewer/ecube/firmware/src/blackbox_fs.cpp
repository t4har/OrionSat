#include "blackbox_fs.h"

#include <LittleFS.h>
#include <esp_task_wdt.h>

#include <atomic>

#include "blackbox.h"

namespace bbfs {

static const char* DIR = "/bb";
static const size_t MAX_FILE_BYTES = 64 * 1024;
static const float KEEP_FREE_FRACTION = 0.15f;
static const uint32_t FLUSH_MS = 250;  // power loss costs at most this much data
static const UBaseType_t QUEUE_LEN = 256;

struct Item {
  uint8_t len;
  uint8_t data[ecube::BB_MAX_RECORD];
};

static QueueHandle_t queue = nullptr;
static SemaphoreHandle_t fsLock = nullptr;
static std::atomic<bool> flushReq{false};
static std::atomic<uint32_t> droppedCount{0};
static bool started = false;
static File cur;
static uint32_t curIndex = 0;
static size_t curBytes = 0;

static String pathOf(uint32_t i) {
  char p[24];
  snprintf(p, sizeof p, "%s/%05lu.bin", DIR, (unsigned long)i);
  return String(p);
}

// Calls fn(index, size) for every log file.
template <typename F>
static void forEachFile(F fn) {
  File root = LittleFS.open(DIR);
  if (!root || !root.isDirectory()) return;
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    const char* name = f.name();
    const char* base = strrchr(name, '/');
    base = base ? base + 1 : name;
    char* end = nullptr;
    unsigned long idx = strtoul(base, &end, 10);
    if (end && strcmp(end, ".bin") == 0) fn((uint32_t)idx, (size_t)f.size());
  }
}

static void makeRoom() {
  size_t budget = (size_t)(LittleFS.totalBytes() * (1.0f - KEEP_FREE_FRACTION));
  while (LittleFS.usedBytes() > budget) {
    uint32_t oldest = UINT32_MAX;
    forEachFile([&](uint32_t i, size_t) {
      if (i < oldest && i != curIndex) oldest = i;
    });
    if (oldest == UINT32_MAX) return;
    LittleFS.remove(pathOf(oldest));
  }
}

static void openNext() {
  if (cur) cur.close();
  curIndex++;
  makeRoom();
  cur = LittleFS.open(pathOf(curIndex), FILE_WRITE);
  curBytes = 0;
}

static void writerTask(void*) {
  esp_task_wdt_add(nullptr);
  uint32_t lastFlush = millis();
  Item it;
  for (;;) {
    esp_task_wdt_reset();
    bool got = xQueueReceive(queue, &it, pdMS_TO_TICKS(100)) == pdTRUE;
    if (xSemaphoreTake(fsLock, pdMS_TO_TICKS(100)) != pdTRUE) {
      if (got) droppedCount++;  // maintenance in progress
      continue;
    }
    if (got && cur) {
      if (curBytes + it.len > MAX_FILE_BYTES) openNext();
      if (cur && cur.write(it.data, it.len) == it.len) curBytes += it.len;
    }
    if (cur && (flushReq || millis() - lastFlush >= FLUSH_MS)) {
      cur.flush();
      flushReq = false;
      lastFlush = millis();
    }
    xSemaphoreGive(fsLock);
  }
}

bool begin() {
  if (started) return true;
  if (!LittleFS.begin(true)) return false;  // formats the partition the first time
  if (!LittleFS.exists(DIR)) LittleFS.mkdir(DIR);
  uint32_t last = 0;
  forEachFile([&](uint32_t i, size_t) {
    if (i > last) last = i;
  });
  curIndex = last;
  openNext();
  if (!cur) return false;
  queue = xQueueCreate(QUEUE_LEN, sizeof(Item));
  fsLock = xSemaphoreCreateMutex();
  if (!queue || !fsLock) return false;
  started = true;
  xTaskCreatePinnedToCore(writerTask, "blackbox", 4096, nullptr, 2, nullptr, 0);
  return true;
}

bool active() { return started; }

bool push(const uint8_t* rec, size_t n) {
  if (!started || n > ecube::BB_MAX_RECORD) return false;
  Item it;
  it.len = (uint8_t)n;
  memcpy(it.data, rec, n);
  if (xQueueSend(queue, &it, 0) != pdTRUE) {
    droppedCount++;
    return false;
  }
  return true;
}

void flushSoon() { flushReq = true; }
uint32_t dropped() { return droppedCount; }
uint32_t currentFile() { return curIndex; }
size_t usedBytes() { return started ? LittleFS.usedBytes() : 0; }
size_t totalBytes() { return started ? LittleFS.totalBytes() : 0; }

// RAII pause of the writer for maintenance
struct Pause {
  bool ok;
  Pause() : ok(started && xSemaphoreTake(fsLock, pdMS_TO_TICKS(2000)) == pdTRUE) {
    if (ok && cur) cur.flush();
  }
  ~Pause() {
    if (ok) xSemaphoreGive(fsLock);
  }
};

void list(Print& out) {
  Pause p;
  if (!p.ok) {
    out.println("!ERR,black box not available");
    return;
  }
  int n = 0;
  forEachFile([&](uint32_t i, size_t sz) {
    out.printf("!F,%lu,%u%s\n", (unsigned long)i, (unsigned)sz, i == curIndex ? ",current" : "");
    n++;
  });
  out.printf("!LIST,%d,%u,%u\n", n, (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
}

bool dump(int32_t index, Print& out) {
  Pause p;
  if (!p.ok) {
    out.println("!ERR,black box not available");
    return false;
  }
  File f = LittleFS.open(pathOf(index < 0 ? curIndex : (uint32_t)index), FILE_READ);
  if (!f) {
    out.printf("!ERR,no file %ld\n", (long)index);
    return false;
  }
  size_t len = f.size();
  uint8_t* buf = (uint8_t*)malloc(len ? len : 1);
  if (!buf) {
    out.println("!ERR,out of memory");
    return false;
  }
  size_t got = f.read(buf, len);
  f.close();
  size_t pos = 0;
  uint32_t skipped = 0, records = 0;
  ecube::BbRecord r;
  char line[200];
  while (ecube::bbNext(buf, got, &pos, &r, &skipped)) {
    ecube::bbFormat(r, line, sizeof line);
    out.print('!');
    out.println(line);
    if (++records % 200 == 0) esp_task_wdt_reset();
  }
  free(buf);
  out.printf("!END,%ld,%lu,%lu\n", (long)(index < 0 ? curIndex : index), (unsigned long)records,
             (unsigned long)skipped);
  return true;
}

void eraseAll(Print& out) {
  Pause p;
  if (!p.ok) {
    out.println("!ERR,black box not available");
    return;
  }
  if (cur) cur.close();
  int n = 0;
  uint32_t idx[256];
  forEachFile([&](uint32_t i, size_t) {
    if (n < 256) idx[n++] = i;
  });
  for (int k = 0; k < n; k++) LittleFS.remove(pathOf(idx[k]));
  curIndex = 0;
  cur = LittleFS.open(pathOf(++curIndex), FILE_WRITE);
  curBytes = 0;
  out.printf("!ERASED,%d\n", n);
}

}  // namespace bbfs
