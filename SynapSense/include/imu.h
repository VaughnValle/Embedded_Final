#pragma once
#include <stdint.h>

// One raw IMU reading (LSB units). Raw int16 keeps the window buffer small:
// 256 samples x 12 bytes = 3 KB.
struct ImuSample {
  int16_t ax, ay, az;   // accelerometer
  int16_t gx, gy, gz;   // gyroscope
};

// Powers up the on-board LSM6DS3TR-C, checks WHO_AM_I and configures it.
bool imuBegin();
// Burst-reads all six axes in one 12-byte I2C transaction.
bool imuRead(ImuSample &out);
