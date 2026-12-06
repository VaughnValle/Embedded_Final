# SynapSense firmware

Wrist-worn tonic-clonic seizure detector on the Seeed XIAO nRF52840 **Sense**.

## Step 1: IMU acquisition + rolling window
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
Shake the board and `|a| std` / `|g| std` should jump. Green LED flashes briefly once per window.
Fast red blinking = IMU not found.

Serial commands: `s` toggles raw CSV streaming (`t_ms,ax,ay,az,gx,gy,gz`, raw LSB)
for recording training data; `w` prints a window summary now.

## Step 2: alerting and response (LED + BLE)
- `include/alert.h` / `src/alert.cpp`: alert state machine and RGB LED patterns.
  The detector only calls `alertRaise(type, confidencePercent)` (every window the
  pattern persists) and optionally `alertClear()`.
- `include/ble_alert.h` / `src/ble_alert.cpp`: Bluefruit GATT service `FFF0`, bonded
  (encrypted) link, 12-byte event packet. Full packet/command spec is in `ble_alert.h`.

### LED meaning (onboard RGB LED)
| Colour  | Seizure type        |
|---------|---------------------|
| Red     | tonic-clonic        |
| Magenta | tonic               |
| Yellow  | clonic              |
| Cyan    | myoclonic           |
| Blue    | atonic (fall-like)  |
| White   | focal motor         |

| Pattern                    | Meaning                         |
|----------------------------|---------------------------------|
| fast 4 Hz blink            | SUSPECTED, 15 s to cancel       |
| double flash every second  | CONFIRMED (not cancelled)       |
| solid green for 1 s        | alert cancelled                 |
| tiny green flash / 2.5 s   | running normally, no alert      |

An alert ends 30 s after the detector stops reporting it (or `alertClear()`, or 5 min max).
After a cancel, new detections are ignored for 60 s. Times are in `config.h`.

### Alert flow
SUSPECTED (BLE packet sent immediately) -> CONFIRMED after 15 s without cancel
-> ENDED when movement stops. Cancel any time before the end -> CANCELLED.
Cancel from: a button between **D1 and GND**, the phone (write `01` to `FFF2`),
or serial `c`.

### Test without the detector
Serial monitor: `1`..`6` simulate a detection of that type, `c` cancel, `x` end, `h` help.

### Phone (nRF Connect)
1. Scan, connect to **SynapSense**.
2. Open the unknown service `FFF0`. Enable notifications on `FFF1` (event) and
   `FFF3` (event text). The phone asks to pair: accept. It stays bonded.
3. Type `1` in the serial monitor: `FFF3` shows `#1 TC 90% SUSP`, then `CONF` after 15 s.
4. Optional: write `02` + Unix time (uint32 LE) to `FFF2` so timestamps are real time.
5. Disconnect the phone, trigger an alert, reconnect and re-enable notifications:
   the queued events arrive (flag bit1 set).
If pairing gets stuck, delete SynapSense from the phone's Bluetooth settings and retry.

## Next
Feature extraction (dominant frequency, rhythmicity) and the two-stage detector
(calls `alertRaise`).
