# E-Cube: firmware + 3D CubeSat viewer

This is the maintained E-Cube software. It replaces `../../sensor_readings/` (see the
[CHANGELOG](../../../../CHANGELOG.md)).

```
ecube/
  firmware/                 PlatformIO project for the E-Cube's ESP32-S3 (streams sensor data over USB)
    src/main.cpp            board glue: Wire, timing, DHT11 task, servo, watchdog, commands
    src/blackbox_fs.cpp     black box on internal flash (writer task)
    lib/ecube_core/         drivers, BMP180 maths, line format, parachute state machine,
                            reset recovery, black-box records (no Arduino: unit-tested on the PC)
    test/test_native/       sensor tests, run on the PC
    test/test_recovery/     recovery system tests (simulated drops), run on the PC
  viewer/                   Python viewer: a 1U CubeSat that moves like the real board
    ecube_ctl.py            arm / status / download the black box
    tests/                  viewer + ecube_ctl tests, no hardware needed
```

PlatformIO's `pio` command is in `~/.platformio/penv/bin/` if it is not on your PATH
(for example `export PATH="$HOME/.platformio/penv/bin:$PATH"`).

## 1. Try everything without hardware

```bash
cd firmware
pio test -e native          # firmware unit tests on this PC
pio run                     # compile for the E-Cube (ESP32-S3)

cd ../viewer
python -m venv .venv && source .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -r requirements.txt -r requirements-dev.txt
python -m pytest tests      # viewer tests
python ecube_viewer.py --demo
```

## 2. Flash the E-Cube

```bash
cd firmware
pio run -t upload            # or open the folder in VS Code + PlatformIO and click Upload
pio device monitor           # look at the lines starting with '#'
```

Build environments (pins are set in `platformio.ini`, not in the code):

| env | board | I2C SDA / SCL | DHT11 |
|---|---|---|---|
| `ecube` (default) | ESP32-S3 E-Cube board, native USB | 36 / 35 | GPIO 37 |
| `esp32dev` | classic ESP32 devkit | 21 / 22 | off |

`pio run -e esp32dev -t upload` flashes a classic devkit.

The boot log shows what was found, for example:

```
# i2c addresses: 0x2C 0x68 0x77
# gyro bias 0.412 -1.020 0.233 dps (noise 0.061)
# found ;MPU(id=0x68)@0x68;QMC5883P@0x2C;BMP180@0x77;
# fields t_ms ax ay az gx gy gz mx my mz pres temp alt hum state
# READY
```

Keep the cube still for about 2 s after reset (gyro calibration). If it moves, the firmware
notices, says `board moved` and tries again (3 tries).

* `no accelerometer found`: wrong I2C pins for your board. Change `-DI2C_SDA` / `-DI2C_SCL` in `platformio.ini`.
* `unknown device at 0x2C (chip-id 0x..)`: the compass is not the expected QMC5883P. Note the chip id and check the part.
* `# errors i2c=.. baro=..` (printed every 5 s if non-zero): wiring or pull-up problems.

## 3. Run the viewer live

Close the serial monitor first (only one program can use the port), then:

```bash
cd viewer
python ecube_viewer.py --port /dev/ttyACM0        # ESP32-S3 native USB; classic ESP32: /dev/ttyUSB0; Windows: COM5
```

On Linux you may need `sudo usermod -aG dialout $USER` (Void: group `uucp`), then log out/in.
The viewer reads the column list from the firmware's `# fields` line, so it also works with
older firmware (13 or 14 columns). The side panel shows the parachute state and the last event.

Keys: `m` magnetometer calibration, `z` zero yaw, `space` record CSV, `q` quit.

## 4. Calibrate the compass (important)

A CubeSat has batteries, solar panels and magnets, so the compass is biased.
Press `m`, rotate the cube slowly through as many orientations as you can (like a figure 8 in 3D),
press `m` again. The result is saved to `mag_cal.json` and reused next time.

The calibration fits an ellipsoid to all the samples, so it still works when you could not
point every axis exactly along the field. On simulated data where only part of the sphere is
covered, it recovers the offset to under 0.5 uT; the old min/max method was off by over 10 uT.
Each axis still needs at least 20 uT of range, or the calibration is refused.

## 5. If the cube moves the wrong way

Sensor axes on the board may differ from the cube axes. Remap them:

```bash
python ecube_viewer.py --port /dev/ttyACM0 --imu-map -y,x,z   # accel + gyro
python ecube_viewer.py --port /dev/ttyACM0 --mag-map -y,x,z   # magnetometer
```

Each name says where the new X, Y, Z come from (`-y,x,z`: new X = -old Y, new Y = old X).
Test: tilt the cube forward/sideways and check the model follows; then rotate it flat about
vertical and check the heading follows your turn. If tilts are right but the heading is wrong or
fights the gyro, fix `--mag-map`. If tilts are wrong, fix `--imu-map`. Use `--no-mag` to ignore the compass.

## 6. Recovery system (parachute, fault recovery, black box)

Built for **drop tests** (drone or building) with a **servo** that releases the parachute.

### Wiring and configuration

In `firmware/platformio.ini`, section `[recovery]`:

| Flag | Default | Meaning |
|---|---|---|
| `SERVO_PIN` | `-1` (not wired) | GPIO of the servo signal wire |
| `SERVO_LOCK_US` / `SERVO_RELEASE_US` | 1000 / 2000 | pulse widths for latched / released |
| `BUZZER_PIN` | `-1` | active buzzer: chirp on arm/disarm, beacon after landing |

With `-1` everything still runs and is logged, but nothing moves. **Power the servo from its own
5 V supply (common ground with the ESP32).** Its current spike at deploy can brown out the board
if it shares the 3.3 V rail.

### How a drop works

```
SAFE --ARM--> ARMED --lifted 5 m--> LIFTED --free fall--> DEPLOYED --still 3 s--> LANDED
                                                                       LOCK --> SAFE
```

1. Pack the chute, then `python ecube_ctl.py --port /dev/ttyACM0 lock` (servo latched, state SAFE).
2. On the ground, at the launch spot: `... arm`. Arming needs a working accelerometer and sets
   the altitude reference. Unplug USB (the board runs on its battery).
3. The drone lifts the cube. Above 5 m it becomes **LIFTED**. Nothing can deploy before that,
   so bumping it on the bench is safe.
4. Release. The accelerometer sees free fall (under 0.35 g for 100 ms) and **the servo opens
   ~0.1 s into the fall**. Backup: if the accelerometer has failed, the barometer deploys after
   a 5 m drop within 1 s (a drone descends at only 2-3 m/s, so landing the drone does not trigger it).
5. After landing (still and level for 3 s): **LANDED**, buzzer beacon.
6. Plug in, `... log dump` to download the flight, then `... lock` to re-latch.

Without a barometer, arming warns you that **any** free fall deploys (no lift check).
Bench test of the servo: `... deploy`, then `... lock`.

### Fault recovery

* **Watchdog**: if the main loop hangs for 5 s the board resets.
* **Reset in flight**: the mission state is kept in RTC memory across resets. A board that resets
  while LIFTED **deploys immediately** when it boots (an open chute is safe, a missed one is not)
  and skips the 2 s gyro calibration. A board that resets while ARMED comes back ARMED.
  Power-off, the reset button and flashing new firmware always start fresh in SAFE.
* **I2C bus recovery**: after 10 failed reads in a row the firmware clocks the bus free,
  restarts the driver and re-detects every sensor. Blank sensor frames (all 0x00 / 0xFF) are
  rejected because they would look like free fall.
* **Safe mode**: after 3 crashes in a row the board runs without the humidity task and the black
  box (the most likely culprits). Parachute logic and streaming keep working. `REBOOT` or a
  minute without crashing clears it.
* Test it on the bench: `ARM`, then type `TEST WDT` (or `TEST PANIC`) in `pio device monitor`.
  The board must reset and print `resumed mission state ARMED after crash/watchdog reset`.

### Black box

Internal flash (about 1.4 MB), written by a separate task so a slow flash write can never delay
the parachute. It records every event (boot and reset reason, arm, lift, deploy with reason and
height, landing, I2C recoveries, commands) plus samples: 100 Hz while LIFTED or DEPLOYED,
10 Hz armed, 2 Hz on the bench. Each record has a checksum, so a power cut loses at most the
last 0.25 s. When the flash is 85 % full the oldest file is deleted.

```bash
python ecube_ctl.py --port /dev/ttyACM0 log list
python ecube_ctl.py --port /dev/ttyACM0 log dump        # current file -> blackbox/bb_NNNNN_*.csv
python ecube_ctl.py --port /dev/ttyACM0 log dump-all
python ecube_ctl.py --port /dev/ttyACM0 log erase
```

The download prints a flight summary (deploy reason, delay after lift, height, resets). Dumps
are refused while ARMED or in flight.

All commands (`STATUS ARM DISARM DEPLOY LOCK LOG ... REBOOT TEST WDT TEST PANIC HELP`) can also be
typed directly in `pio device monitor`.

## Use it with the plotter too

The firmware stream also works with the `imuplot` tool:

```bash
python -m imuplot --port /dev/ttyACM0 --baud 460800 \
  --fields t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum,state \
  --panel "Accel=ax,ay,az" --panel "Gyro=gx,gy,gz" --panel "Mag=mx,my,mz"
```

## Notes

* Supported chips (auto-detected): MPU6050/6500/9250/9255 and clones (accel+gyro), ADXL345 (accel),
  HMC5883L / QMC5883L / QMC5883P (compass), BMP180 (pressure, temperature, relative altitude),
  DHT11 (humidity, on a fixed pin). Missing sensors are sent as `nan` and the viewer adapts.
* Altitude is relative to the mean pressure of the first 10 readings after boot.
* `temp` comes from the BMP180; the DHT11 temperature is used only if there is no BMP180.
* The DHT11 is read in its own task on the second core, so it never delays the 100 Hz stream.
