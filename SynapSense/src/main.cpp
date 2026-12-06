// SynapSense - step 1: timer-driven IMU acquisition into a rolling window.
//
// A FreeRTOS software timer fires every SAMPLE_PERIOD_TICKS and releases a
// semaphore. loop() blocks on that semaphore, so between samples the CPU idles
// (FreeRTOS tickless idle -> low power) instead of busy-waiting with delay().
// Each sample is pushed into a 5 s ring buffer; every 2.5 s the window is
// copied out and summarised (placeholder for the seizure classifier).
//
// Alerts (RGB LED + BLE notifications) live in alert.cpp / ble_alert.cpp; the
// detector reports with alertRaise(type, confidence).
//
// Serial commands (115200 baud):  's' toggle raw CSV streaming (for logging
// training data),  'w' print one window summary now,  '1'..'6' simulate a
// detection of that seizure type,  'c' cancel alert,  'x' end alert,  'h' help.
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "imu.h"
#include "window.h"
#include "alert.h"
#include "ble_alert.h"

static SoftwareTimer sampleTimer;
static SemaphoreHandle_t sampleSem;
static SampleWindow window;
static ImuSample snap[WINDOW_SAMPLES];   // analysis copy, static to keep it off the stack
static bool streamCsv = false;
static uint32_t sampleCount = 0, readErrors = 0, missedTicks = 0;

static void onSampleTimer(TimerHandle_t) {
  // Runs in the timer task: keep it short, just wake the sampler.
  if (xSemaphoreGive(sampleSem) != pdTRUE) missedTicks++;  // previous sample not taken yet
}

static void blink(uint8_t pin, uint32_t ms) {
  digitalWrite(pin, LED_ON);
  delay(ms);
  digitalWrite(pin, LED_OFF);
}

// Basic per-window statistics. These are the first features the detector will
// use: tonic-clonic jerking shows up as high, sustained variance in |a| and |g|.
static void summariseWindow() {
  window.snapshot(snap);
  float sumA = 0, sumA2 = 0, minA = 1e9f, maxA = 0, sumG = 0, sumG2 = 0;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    const ImuSample &s = snap[i];
    float a = sqrtf((float)s.ax * s.ax + (float)s.ay * s.ay + (float)s.az * s.az) * ACCEL_G_PER_LSB;
    float g = sqrtf((float)s.gx * s.gx + (float)s.gy * s.gy + (float)s.gz * s.gz) * GYRO_DPS_PER_LSB;
    sumA += a; sumA2 += a * a; sumG += g; sumG2 += g * g;
    if (a < minA) minA = a;
    if (a > maxA) maxA = a;
  }
  const float n = WINDOW_SAMPLES;
  float meanA = sumA / n, stdA = sqrtf(fmaxf(sumA2 / n - meanA * meanA, 0));
  float meanG = sumG / n, stdG = sqrtf(fmaxf(sumG2 / n - meanG * meanG, 0));
  // TODO(detector): the classifier goes here. When it fires, call e.g.
  //   alertRaise(SEIZURE_TONIC_CLONIC, confidencePercent);
  // on every window the pattern persists (and optionally alertClear() when it stops).
  Serial.printf("WIN n=%lu |a| mean=%.3fg std=%.3fg p2p=%.3fg  |g| mean=%.1fdps std=%.1fdps  err=%lu missed=%lu\n",
                sampleCount, meanA, stdA, maxA - minA, meanG, stdG, readErrors, missedTicks);
}

static void printHelp() {
  Serial.println("Commands: s=CSV stream  w=window summary  c=cancel alert  x=end alert");
  Serial.println("  simulate detection: 1=tonic-clonic(red) 2=tonic(magenta) 3=clonic(yellow)");
  Serial.println("                      4=myoclonic(cyan) 5=atonic(blue) 6=focal-motor(white)");
}

static void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 's') {
      streamCsv = !streamCsv;
      if (streamCsv) Serial.println("t_ms,ax,ay,az,gx,gy,gz");
    } else if (c == 'w') {
      summariseWindow();
    } else if (c >= '1' && c <= '6') {
      Serial.printf("TEST: simulated %s detection\n", seizureTypeName((SeizureType)(c - '0')));
      alertRaise((SeizureType)(c - '0'), 90);
    } else if (c == 'c') {
      alertCancel();
    } else if (c == 'x') {
      alertClear();
    } else if (c == 'h' || c == '?') {
      printHelp();
    }
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);   // don't hang when on battery
  Serial.println("SynapSense: IMU acquisition + alerts");

  alertBegin();      // RGB LED pins, LED pattern timer, cancel button
  bleAlertBegin();   // alert GATT service + advertising
  printHelp();

  if (!imuBegin()) {
    Serial.println("ERROR: IMU not found (is this the Sense board?)");
    while (true) blink(LED_RED, 100), delay(400);
  }
  Serial.printf("IMU ok. Sampling at %.1f Hz, window %d samples (%.1f s), hop %d\n",
                SAMPLE_RATE_HZ, WINDOW_SAMPLES, WINDOW_SAMPLES / SAMPLE_RATE_HZ, HOP_SAMPLES);

  sampleSem = xSemaphoreCreateBinary();
  sampleTimer.begin(SAMPLE_PERIOD_TICKS * 1000 / 1024, onSampleTimer);  // ms arg
  // SoftwareTimer::begin takes ms and rounds to ticks; set the exact period:
  xTimerChangePeriod(sampleTimer.getHandle(), SAMPLE_PERIOD_TICKS, 0);
  sampleTimer.start();
}

void loop() {
  // Sleep until the timer says it's time for the next sample.
  if (xSemaphoreTake(sampleSem, portMAX_DELAY) != pdTRUE) return;

  alertPoll();          // alert timing, cancel button, BLE commands/backlog
  handleSerial();

  ImuSample s;
  if (!imuRead(s)) { readErrors++; return; }
  sampleCount++;

  if (streamCsv) {
    Serial.printf("%lu,%d,%d,%d,%d,%d,%d\n", millis(), s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
  }

  if (window.push(s)) {
    if (!streamCsv) summariseWindow();
    alertHeartbeat();   // short green flash per analysed window (skipped during alerts)
  }
}
