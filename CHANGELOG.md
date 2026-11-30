# Changelog

## 2026-11-30: Recovery system (firmware 1.2)

Three parts, designed for **drop tests from a drone or building with a servo-released
parachute**. Operating instructions are in `Cube_viewer/ecube/README.md` section 6.

### How each change was checked

* **Built**: no warnings for `ecube` and `esp32dev`, both with the default "not wired" pins and with a servo and buzzer configured.
* **Unit-tested**: 53 firmware tests (26 new: 25 in `test/test_recovery`, 1 in `test/test_native`) and 25 viewer/tool tests pass. The new tests include whole simulated drops at 100 Hz. Each safety rule (lift check, minimum free-fall time, barometer backup) was broken on purpose to confirm its test fails.
* **Needs hardware**: nothing has run on the board yet. See "To check on the board" below.

### 1. Parachute recovery (`lib/ecube_core/mission.*`)

* State machine `SAFE → ARMED → LIFTED → DEPLOYED → LANDED`. Armed by the `ARM` command; `LOCK` re-latches the servo after repacking.
* **Primary trigger: free fall.** Under 0.35 g for 100 ms deploys about 0.1 s into the drop. *Tested: deploys ≤ 120 ms after release.*
* **Nothing can deploy before the cube is 5 m above the arming point.** Bench bumps and tosses are ignored, and 60 ms of turbulence in flight is ignored. *Tested.*
* **Backup trigger: barometer**, a 5 m drop within 1 s, for when the accelerometer fails. A drone descending at 3 m/s does not trigger it, and the state returns to ARMED. *Tested: deploys within 1.8 s with a dead accelerometer; a drone landing without release causes no deploy.*
* Landed = still and level for 3 s, not sooner than 2 s after deploy. Then a buzzer beacon. *Tested.*
* Without a barometer, arming succeeds with a warning that any free fall deploys. Arming without an accelerometer is refused. *Tested.*
* Servo (LEDC 50 Hz) and buzzer pins are configured in `platformio.ini` `[recovery]`. **Default `-1`: nothing moves until you set the wiring.**

### 2. Fault recovery (`lib/ecube_core/recovery.*`, `src/main.cpp`)

* **Task watchdog** on the main loop (5 s), the DHT11 task and the black-box task. *Built. Confirmed in the SDK config that the watchdog resets the board rather than just printing a warning.*
* **The mission state survives resets** (RTC memory, checked by CRC and build ID). A reset while LIFTED or DEPLOYED **deploys at the very start of the next boot**, before sensors are scanned, and skips gyro calibration using the saved bias. ARMED resumes ARMED. Power-on, the reset button, a new firmware build or corrupted memory always start fresh in SAFE. *Tested.*
* **Safe mode** after 3 crashes or brownouts in a row: no DHT11 task, no black box. Parachute logic and streaming keep running. Cleared by `REBOOT` or 60 s without a crash. *Tested.*
* **I2C bus recovery**: after 10 consecutive failures (at most once per second) the firmware sends 9 clock pulses and a STOP, restarts Wire, re-detects and re-initialises the sensors, and keeps the barometer reference. Losing the accelerometer is logged. *Decision logic tested; the pin sequence needs hardware.*
* **Blank MPU frames (all 0x00 / all 0xFF) are rejected.** They decode to about 0 g and would have looked like free fall, for example right after an I2C recovery. *Tested.*
* Reset reason, boot count and crash streak are printed at boot and stored in the black box. `TEST WDT` / `TEST PANIC` crash the board on purpose to check recovery on the bench.

### 3. Black box (`lib/ecube_core/blackbox.*`, `src/blackbox_fs.*`)

* LittleFS on the internal flash ("spiffs" partition, about 1.4 MB). A new file per boot and every 64 KB; the oldest is deleted at 85 % full.
* Writes happen in a **separate task on core 0 with a 256-record queue**. The 100 Hz loop never waits for flash; when the queue is full the record is dropped and counted.
* Framed records (`0xA5 | type | len | payload | CRC-8`). The decoder skips damaged or half-written records and still recovers the rest. *Tested: corrupted record, record cut by a power loss, stray `0xA5` bytes.*
* Logs every event (boot, arm, lift, deploy with reason and height, landing, I2C recovery, safe mode, commands) and samples: 100 Hz LIFTED/DEPLOYED, 10 Hz ARMED, 2 Hz SAFE, 1 Hz LANDED. Flushed every 250 ms and after every event.

### Serial commands and tools

* New commands: `STATUS ARM DISARM DEPLOY LOCK LOG LIST|DUMP <n>|ERASE REBOOT TEST WDT|PANIC HELP`. They are case-insensitive, arguments are checked strictly (`ARM NOW` is rejected), and over-long input is dropped. Dumps and erase are refused while armed or in flight. *Parser tested.*
* **`viewer/ecube_ctl.py`** (new): sends commands and downloads the black box to CSV (`bb_NNNNN_samples/events/boots.csv`). It checks that no records were lost on the link and prints a flight summary. *Tested.*
* The stream has a new **`state`** column (15 fields). The viewer shows the chute state and the last `# event` line, and still accepts 13- and 14-column firmware. *Tested.*

### Known limits

* The deploy thresholds are first guesses from physics (free fall ≈ 0 g; a drone descends at 2–3 m/s). Tune them in `MissionConfig` after the first real drops, using the black-box data.
* The black box lasts about 30 min at 10 Hz (armed), and about 3 min at the full 100 Hz flight rate (61-byte samples, about 1.2 MB usable). That is plenty for drop tests but not for long flights; that would need an SD card.
* The mission state survives resets but not power loss. If the battery disconnects in flight, the board comes back SAFE and will not deploy. Secure the battery connector.

### To check on the board

1. With no servo wired: `ARM`, `STATUS`, `DISARM`, `DEPLOY`, `LOCK` all answer and appear in `log dump`.
2. Wire the servo and set `SERVO_PIN`. `DEPLOY` / `LOCK` move it the right way; swap `SERVO_LOCK_US` / `SERVO_RELEASE_US` if not.
3. `ARM`, then `TEST WDT`: the board resets about 5 s later and prints `resumed mission state ARMED`.
4. Hand test with no chute: arm on the ground floor and carry the cube up a stairwell at least 6 m (watch for `LIFTED`). Up there, drop it about 1 m onto a cushion: expect `DEPLOY freefall`.
5. Pull the USB/battery during logging, then `log dump`: everything up to the cut should be there.

## 2026-11-30: E-Cube software consolidation

The repo had two E-Cube firmwares that did not agree. `sensor_readings/` matched the board
(ESP32-S3) but had driver bugs. `Cube_viewer/ecube/` was the better design but targeted a classic
ESP32 with different pins. This change makes **`tests/ECube_Kit/Cube_viewer/ecube/`** the single
maintained version, ports it to the E-Cube board, and adds tests that run without hardware.

### How each change was checked

* **Built**: compiles with no warnings for `ecube` (ESP32-S3) and `esp32dev` (PlatformIO espressif32 8.0.0, Arduino core 3.3.12).
* **Unit-tested**: 27 firmware tests (`pio test -e native`) and 19 viewer tests (`python -m pytest tests`) pass.
* **Needs hardware**: nothing has been run on the real board yet. See "To check on the board" below.

### Firmware: `Cube_viewer/ecube/firmware/`

**Board support**
* Default build target is now the E-Cube's **ESP32-S3** (`env:ecube`): native USB serial, I2C on GPIO 36/35 (the pins `sensor_readings` used), DHT11 on GPIO 37. The classic ESP32 stays available as `env:esp32dev` (pins 21/22). *Built.*
* Pins are set per board in `platformio.ini` build flags instead of being hard-coded in `main.cpp`. *Built.*
* The platform version is pinned so every team member builds with the same toolchain. *Built.*

**New sensor support**
* **QMC5883P compass driver** (address 0x2C). The E-Cube's GY-271 answers at 0x2C, which is a QMC5883P, not the QMC5883L the old library supports. The two chips have different register maps. Detected by chip ID 0x80; data read from 0x01. The init sequence comes from the QST datasheet example. *Unit-tested; **needs hardware**.*
* **DHT11 humidity** is read in its own FreeRTOS task on core 0, so it never delays the 100 Hz IMU loop. Every wait has a timeout, and values go stale (`nan`) after 3 failed reads. The old library waited 500 ms per read and could hang forever. *Decoding unit-tested; pin timing **needs hardware**.*
* MPU clone chip ID **0x98** is accepted (the old driver accepted it; the new firmware would have rejected the board). 0x72 and 0x73 (MPU9255) were also added. *Unit-tested.*

**Robustness**
* Unknown chips are reported instead of silently ignored, for example `# unknown device at 0x2C (chip-id 0x..)`. *Unit-tested.*
* **Gyro calibration checks the board is still.** If the noise is above 1 °/s it retries (3 tries) and warns, instead of saving a wrong bias. *Unit-tested.*
* The BMP180 calibration is validated (rejects all-0x00 or all-0xFF reads), and a division-by-zero guard was added. *Unit-tested against the datasheet worked example (15.0 °C, 69964 Pa).*
* I2C and barometer error counters are printed every 5 s when non-zero. *Built.*
* If the loop falls behind, it resyncs instead of sending a burst of stale samples. *Built.*
* On native USB, a full serial buffer no longer stalls the loop (TX timeout 0). *Built.*
* `# found` and `# fields` are repeated every 5 s, so a viewer that connects late still learns the format. *Built.*

**Telemetry format**
* A **`hum`** column (humidity %) was added: `t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum`.
* Missing values are always written as `nan`, never `-nan`. *Unit-tested (golden line shared with the viewer tests).*
* `temp` comes from the BMP180, with the DHT11 as a fallback.

**Structure**
* Drivers, decoders, BMP180 maths and line formatting moved into `lib/ecube_core/`, which has no Arduino dependency. A small `I2CBus` interface lets the unit tests run every driver against a fake bus. `src/main.cpp` now only holds the board-specific code (Wire, timing, DHT task, serial output).
* New `env:native` and `test/test_native/` (Unity).

### Viewer: `Cube_viewer/ecube/viewer/`

* **Compass calibration now uses a least-squares ellipsoid fit** instead of a min/max box, falling back to min/max if the fit is degenerate. Testing showed min/max needs the cube to point every axis exactly along the field. With partial coverage it was off by more than 10 µT; the fit recovers the offset to within 0.5 µT. *Unit-tested.* Existing `mag_cal.json` files still load.
* **Column names are read from the firmware's `# fields` line.** Before that line arrives, 13- and 14-column layouts are recognised by count, so old and new firmware both work. `--fields` still forces names. *Unit-tested.*
* Humidity is shown in the side panel and recorded in CSVs.
* The synthetic data generator is now `synth_samples()`, shared by `--demo` and the tests.
* New `tests/` folder (19 tests): quaternion maths, both filter modes against known attitudes, MARG tracking of a tumbling cube, calibration, parsing, recording. Also added `requirements-dev.txt` (pytest).

### Docs and housekeeping

* `Cube_viewer/ecube/README.md` updated: build environments, `/dev/ttyACM0` for native USB, how to run the tests, new boot-log messages.
* `tests/ECube_Kit/README.md` now lists the folders and their status. `sensor_readings/LEGACY.md` explains why that folder is superseded.
* The stale KiCad lock files in `Schematics/` were removed (they made KiCad report the project as open on another machine).
* Added `.gitignore` for build output, caches, the virtualenv and recordings.

### Not changed (left for the team)

* **`sensor_readings/`**: left as it was, for reference. Its known issues are listed in `LEGACY.md`.
* **`Schematics/`**: still empty placeholder files.
* **`tools/simulate_movements.py`**: still empty. **`tools/flight_controller_sim.py`**: untouched.
* **`.gitmodules`** points to `firmware/FreeRTOS` and the STM32F4 HAL, but `firmware/` does not exist. Decide whether the flight computer is still an STM32, given the ESP32-S3 already runs FreeRTOS.
* No BMP280 support. It is reported as `unsupported pressure sensor` if one is fitted.

### To check on the board

1. `pio run -t upload`, then `pio device monitor`. The boot log should list `QMC5883P@0x2C`. If it prints `unknown device at 0x2C`, send the chip ID shown.
2. Rotate the board flat: `mx`/`my` should change smoothly with a total field of about 25–65 µT. If the values stay constant or zero, the QMC5883P init sequence needs adjusting.
3. `hum` should show a plausible room humidity after about 4 s. A constant `nan` means the DHT11 timing or the pin is wrong.
4. Gyro calibration: reset while still (expect noise below 0.2 °/s), then reset while moving (expect the `board moved` retry).
5. Run the viewer with `--port /dev/ttyACM0`, calibrate with `m`, and check the axis maps (README section 5).
6. GPIO 35–37 are taken by memory on ESP32-S3 modules with octal PSRAM. Confirm the module variant before choosing the flight board.
