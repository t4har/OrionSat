# E-Cube kit test projects

Software for the E-Cube development kit (ESP32-S3 + MPU6050 + QMC5883P compass + BMP180 + DHT11),
used to test OrionSat's attitude sensing on the bench.

| Folder | Status | What it is |
|---|---|---|
| [Cube_viewer/ecube/](Cube_viewer/ecube/) | **Maintained** | Firmware (auto-detects sensors, 100 Hz stream) + 3D viewer with compass fusion and calibration. Unit-tested on the PC. Start here. |
| [sensor_readings/](sensor_readings/) | Legacy | First demo: fixed sensor drivers, 50 Hz stream with compass heading only. Kept for reference; superseded by `Cube_viewer/ecube`. Known issues are listed in the [CHANGELOG](../../CHANGELOG.md). |
| [Schematics/](Schematics/) | Empty | KiCad project placeholder: the schematic and PCB have not been drawn yet. |
