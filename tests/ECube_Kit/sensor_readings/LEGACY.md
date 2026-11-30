# Legacy: superseded by `../Cube_viewer/ecube`

This was the first E-Cube demo. It is kept for reference and is no longer developed.
Use [`../Cube_viewer/ecube`](../Cube_viewer/ecube/) instead. It runs on the same board
(`pio run -e ecube`) and fixes these known issues:

* The compass at 0x2C is driven with the QMC5883L library, but 0x2C is a QMC5883P, which has a
  different register map. The heading is very likely meaningless.
* The DHT11 library waits 500 ms before every read, and its bit loops have no timeout. The 50 Hz
  loop stalls for more than half a second every 2 s, and a disconnected sensor can hang the board.
* The compass heading is displayed but not fused, so yaw drifts in `data_viewer.py`.
* The BMP180 temperature is discarded; only the DHT11 temperature (1 C resolution) is sent.
