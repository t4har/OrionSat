// Serial command parser. Commands are plain text lines, case-insensitive:
//
//   STATUS            mission state, sensors, boot/crash info, black-box usage
//   ARM               arm the parachute (only from SAFE, needs an accelerometer)
//   DISARM            ARMED / LIFTED -> SAFE
//   DEPLOY            release the parachute now (bench test of the servo)
//   LOCK              servo back to latched, state SAFE (after repacking the chute)
//   LOG LIST          list black-box files
//   LOG DUMP <n>      print file n as CSV lines starting with '!' (only in SAFE / LANDED)
//   LOG ERASE         delete all black-box files (only in SAFE)
//   REBOOT            restart (clears the crash counter)
//   TEST WDT          hang on purpose: the watchdog must reset the board and it must resume
//   TEST PANIC        crash on purpose (same check, via a panic reset)
//   HELP
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ecube {

enum class Cmd : uint8_t { None, Unknown, Status, Arm, Disarm, Deploy, Lock, LogList, LogDump, LogErase, Reboot, Help, TestWdt, TestPanic };

struct ParsedCmd {
  Cmd cmd;
  int32_t arg;  // LOG DUMP file number, -1 if missing
};

ParsedCmd parseCommand(const char* line);

// Collects characters into lines without blocking. push() returns true when a full
// line is ready in line(); over-long lines are discarded.
class LineBuffer {
 public:
  bool push(char c);
  const char* line() const { return buf_; }

 private:
  char buf_[64] = {};
  size_t n_ = 0;
  bool overflow_ = false;
};

}  // namespace ecube
