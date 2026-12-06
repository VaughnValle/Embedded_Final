#pragma once
#include "config.h"
#include "imu.h"

// Fixed-size ring buffer holding the most recent WINDOW_SAMPLES IMU readings.
// push() is O(1); snapshot() copies the window out oldest-first so analysis
// code can work on a plain array while sampling keeps going.
class SampleWindow {
 public:
  // Returns true every HOP_SAMPLES once the window has filled.
  bool push(const ImuSample &s) {
    buf_[head_] = s;
    head_ = (head_ + 1) % WINDOW_SAMPLES;
    if (count_ < WINDOW_SAMPLES) count_++;
    if (++sinceHop_ >= HOP_SAMPLES && count_ == WINDOW_SAMPLES) {
      sinceHop_ = 0;
      return true;
    }
    return false;
  }

  void snapshot(ImuSample *out) const {
    for (int i = 0; i < WINDOW_SAMPLES; i++)
      out[i] = buf_[(head_ + i) % WINDOW_SAMPLES];   // head_ = oldest when full
  }

 private:
  ImuSample buf_[WINDOW_SAMPLES];
  int head_ = 0, count_ = 0, sinceHop_ = 0;
};
