# SynapSense firmware

Wrist-worn tonic-clonic seizure detector on the Seeed XIAO nRF52840 **Sense**.

## Step 1 (this commit): IMU acquisition + rolling window
- `src/imu.cpp`: small driver for the on-board LSM6DS3TR-C (I2C on `Wire1`,
  powered from P1.08). 104 Hz ODR, +/-8 g, +/-2000 dps, one 12-byte burst read per sample.
- `src/main.cpp`: FreeRTOS software timer at 51.2 Hz wakes the main loop through a
  semaphore, so the CPU sleeps between samples. Samples go into a 5 s ring buffer
  (`include/window.h`); every 2.5 s the window is copied out and summarised.
- Settings are in `include/config.h`.

## Build / flash
1. Open this folder in VS Code with the PlatformIO extension.
2. Build, then Upload (double-tap reset if the port isn't found).
3. Serial Monitor at 115200.

Expected output: `IMU ok. Sampling at 51.2 Hz ...` then a `WIN ...` line every 2.5 s.
Shake the board and `|a| std` / `|g| std` should jump. Green LED flashes once per window.
Fast red blinking = IMU not found.

Serial commands: `s` toggles raw CSV streaming (`t_ms,ax,ay,az,gx,gy,gz`, raw LSB)
for recording training data; `w` prints a window summary now.

## Next
Feature extraction (dominant frequency, rhythmicity), two-stage detector,
LED + cancel window, BLE alert service.
