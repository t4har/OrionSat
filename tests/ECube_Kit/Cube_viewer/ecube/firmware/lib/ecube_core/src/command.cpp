#include "command.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

namespace ecube {

// Copies the next whitespace-separated word, upper-cased, into w. Returns the rest.
static const char* word(const char* p, char* w, size_t n) {
  while (*p && isspace((unsigned char)*p)) p++;
  size_t k = 0;
  while (*p && !isspace((unsigned char)*p)) {
    if (k + 1 < n) w[k++] = (char)toupper((unsigned char)*p);
    p++;
  }
  w[k] = 0;
  return p;
}

ParsedCmd parseCommand(const char* line) {
  char a[16], b[16], c[16], d[16];
  const char* p = word(line, a, sizeof a);
  p = word(p, b, sizeof b);
  p = word(p, c, sizeof c);
  word(p, d, sizeof d);
  ParsedCmd r{Cmd::Unknown, -1};
  if (!a[0]) return {Cmd::None, -1};

  auto single = [&](const char* name, Cmd cmd) {
    if (strcmp(a, name) == 0 && !b[0]) r.cmd = cmd;
  };
  single("STATUS", Cmd::Status);
  single("ARM", Cmd::Arm);
  single("DISARM", Cmd::Disarm);
  single("DEPLOY", Cmd::Deploy);
  single("LOCK", Cmd::Lock);
  single("REBOOT", Cmd::Reboot);
  single("HELP", Cmd::Help);
  if (strcmp(a, "TEST") == 0 && !c[0]) {
    if (strcmp(b, "WDT") == 0) r.cmd = Cmd::TestWdt;
    if (strcmp(b, "PANIC") == 0) r.cmd = Cmd::TestPanic;
  }
  if (strcmp(a, "LOG") == 0 && !d[0]) {
    if (strcmp(b, "LIST") == 0 && !c[0]) r.cmd = Cmd::LogList;
    if (strcmp(b, "ERASE") == 0 && !c[0]) r.cmd = Cmd::LogErase;
    if (strcmp(b, "DUMP") == 0) {
      char* end = nullptr;
      long v = c[0] ? strtol(c, &end, 10) : -1;
      if (c[0] && (*end || v < 0)) return r;  // not a number
      r.cmd = Cmd::LogDump;
      r.arg = (int32_t)v;
    }
  }
  return r;
}

bool LineBuffer::push(char ch) {
  if (ch == '\r' || ch == '\n') {
    bool ready = n_ > 0 && !overflow_;
    buf_[n_] = 0;
    n_ = 0;
    overflow_ = false;
    return ready;
  }
  if (n_ + 1 >= sizeof buf_) {
    overflow_ = true;
    return false;
  }
  buf_[n_++] = ch;
  return false;
}

}  // namespace ecube
