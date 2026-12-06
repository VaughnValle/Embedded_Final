#pragma once
// ---- Sampling ---------------------------------------------------------------
// FreeRTOS on the Adafruit nRF52 core ticks at 1024 Hz, so the sample period is
// set in ticks. 20 ticks -> 51.2 Hz, enough for clonic jerking (~1-8 Hz).
#define SAMPLE_PERIOD_TICKS   20
#define SAMPLE_RATE_HZ        (1024.0f / SAMPLE_PERIOD_TICKS)   // 51.2 Hz

// ---- Analysis window --------------------------------------------------------
// 256 samples = 5.0 s window, re-analysed every 128 samples (2.5 s, 50% overlap).
// Power of two so an FFT can be dropped in later for dominant frequency.
#define WINDOW_SAMPLES        256
#define HOP_SAMPLES           128

// ---- IMU full-scale ranges (must match imu.cpp register setup) ---------------
#define ACCEL_G_PER_LSB       (0.244f / 1000.0f)   // +/-8 g
#define GYRO_DPS_PER_LSB      (70.0f  / 1000.0f)   // +/-2000 dps

// ---- LEDs (XIAO RGB LED is active-low) ---------------------------------------
#define LED_ON   LOW
#define LED_OFF  HIGH
