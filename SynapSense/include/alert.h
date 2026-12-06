#pragma once
#include <stdint.h>

// ============================================================================
// Alerting and response: on-device RGB LED + BLE event packets to the phone.
//
// The detector (classifier) only needs three calls:
//
//   alertBegin();                         // once, in setup(), after bleAlertBegin()
//   alertRaise(SEIZURE_TONIC_CLONIC, 87); // every window the pattern is seen
//   alertClear();                         // optional: detector says it's over
//
// and loop() must call alertPoll() regularly (it already runs at 51.2 Hz).
//
// Life of one alert:
//   alertRaise()  -> SUSPECTED: fast blink in the type's colour, BLE packet sent
//                    at once (don't wait: the wearer may be unable to respond).
//                    The wearer has ALERT_CANCEL_WINDOW_MS to cancel.
//   no cancel     -> CONFIRMED: slower double-flash, second BLE packet.
//   cancel        -> CANCELLED: green "ok" flash, BLE packet, then a cooldown
//                    so the same ongoing motion doesn't immediately re-alert.
//   detector stops calling alertRaise() for ALERT_HOLD_MS, or alertClear()
//                 -> ENDED: LED off, BLE packet with the event duration.
// Repeated alertRaise() calls for the same type while an alert is active only
// refresh it (one alert per continuous event, no packet spam).
// ============================================================================

// Seizure types the detector can report. Values go on the air, keep them stable.
// FIRST GUESS - confirm with the detection teammate which ones they output.
enum SeizureType : uint8_t {
  SEIZURE_NONE        = 0,
  SEIZURE_TONIC_CLONIC = 1,  // generalized / focal-to-bilateral TC  -> RED
  SEIZURE_TONIC       = 2,   // sustained stiffening/posture          -> MAGENTA
  SEIZURE_CLONIC      = 3,   // rhythmic jerking without tonic phase  -> YELLOW
  SEIZURE_MYOCLONIC   = 4,   // brief repeated shock-like jerks       -> CYAN
  SEIZURE_ATONIC      = 5,   // loss of tone / fall-like impact       -> BLUE
  SEIZURE_FOCAL_MOTOR = 6,   // repetitive automatisms, one arm       -> WHITE
  SEIZURE_TYPE_COUNT
};

// Event status values carried in the BLE packet.
enum AlertStatus : uint8_t {
  ALERT_SUSPECTED = 1,  // just detected, cancel window open
  ALERT_CONFIRMED = 2,  // cancel window passed without a cancel
  ALERT_CANCELLED = 3,  // wearer (button / phone / serial) cancelled it
  ALERT_ENDED     = 4,  // movement stopped / detector cleared / timed out
};

// What the BLE layer sends. Filled by the alert module.
struct AlertEvent {
  uint16_t seq;          // increments per packet, lets the phone spot gaps
  SeizureType type;
  AlertStatus status;
  uint8_t confidence;    // 0-100 %
  uint32_t startMs;      // millis() when the alert was first raised
  uint32_t durationMs;   // how long the alert has been running at this packet
};

void alertBegin();
// Called by the detector. confidence 0-100 (values >100 are clamped).
// Ignored during the cooldown after a cancel.
void alertRaise(SeizureType type, uint8_t confidence);
// Called by the detector when the event is over (optional; ALERT_HOLD_MS also ends it).
void alertClear();
// Wearer cancels / acknowledges the current alert (button, phone or serial).
// Safe to call from any task; the work happens in alertPoll().
void alertCancel();
// Run the state machine and BLE sending. Call from loop().
void alertPoll();
// Short green flash once per analysed window, only when no alert is showing.
void alertHeartbeat();

bool alertActive();
const char *seizureTypeName(SeizureType t);   // long name, for serial logs
const char *seizureTypeCode(SeizureType t);   // 2-3 letter code, for the BLE text
const char *alertStatusName(AlertStatus s);
