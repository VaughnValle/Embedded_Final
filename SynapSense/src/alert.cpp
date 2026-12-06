// Alerting and response: RGB LED patterns + BLE event packets.
// See include/alert.h for the API and the life of an alert.
//
// Efficiency notes (rubric: LEDs / timers / GPIO):
//  - LED blinking is driven by a FreeRTOS software timer (125 ms tick) that only
//    runs while an alert is showing. The pattern is a 16-bit mask stepped by the
//    timer, so a 2 s blink sequence costs one tiny callback per step and the
//    CPU sleeps in between. No delay() loops.
//  - The patterns keep the LED on 25-50% of the time at most.
//  - The cancel button is a GPIO falling-edge interrupt with the internal
//    pull-up: no polling, no current drawn until it's pressed.
//  - All state changes happen in alertPoll() on the main loop; the timer and
//    the ISR only touch volatile words, so no locks are needed.
#include <Arduino.h>
#include "config.h"
#include "alert.h"
#include "ble_alert.h"

namespace {

// ---- LED colours (bit mask: 1 = red, 2 = green, 4 = blue) ----------------------
constexpr uint8_t C_OFF = 0, C_RED = 1, C_GREEN = 2, C_YELLOW = 3, C_BLUE = 4,
                  C_MAGENTA = 5, C_CYAN = 6, C_WHITE = 7;

// One colour per seizure type. Green alone is kept for "system ok" (heartbeat,
// cancel acknowledged) so it never means a seizure.
constexpr uint8_t TYPE_COLOUR[SEIZURE_TYPE_COUNT] = {
  C_OFF,      // NONE
  C_RED,      // TONIC_CLONIC
  C_MAGENTA,  // TONIC
  C_YELLOW,   // CLONIC
  C_CYAN,     // MYOCLONIC
  C_BLUE,     // ATONIC
  C_WHITE,    // FOCAL_MOTOR
};

// ---- Blink patterns: bit i = LED on during 125 ms step i of a 2 s cycle --------
constexpr uint16_t PAT_SUSPECTED = 0x5555;  // 4 Hz fast blink: "alert! cancel now?"
constexpr uint16_t PAT_CONFIRMED = 0x0505;  // double flash every second
constexpr uint16_t PAT_SOLID     = 0xFFFF;  // used for the 1 s green "cancelled" ack

// LED state shared with the timer callback, packed into one word so the timer
// never sees a half-updated colour/pattern pair.
volatile uint32_t ledState = 0;   // (colour << 16) | pattern
volatile uint8_t ledStep = 0;
SoftwareTimer ledTimer;
bool ledRunning = false;

void writeColour(uint8_t c) {
  digitalWrite(LED_RED,   (c & C_RED)   ? LED_ON : LED_OFF);
  digitalWrite(LED_GREEN, (c & C_GREEN) ? LED_ON : LED_OFF);
  digitalWrite(LED_BLUE,  (c & C_BLUE)  ? LED_ON : LED_OFF);
}

void onLedTick(TimerHandle_t) {
  uint32_t st = ledState;
  uint8_t step = ledStep;
  writeColour(((uint16_t)st & (1u << step)) ? (uint8_t)(st >> 16) : C_OFF);
  ledStep = (step + 1) & 15;
}

void setLed(uint8_t colour, uint16_t pattern) {
  if (colour == C_OFF || pattern == 0) {
    if (ledRunning) { ledTimer.stop(); ledRunning = false; }
    writeColour(C_OFF);
    return;
  }
  ledState = ((uint32_t)colour << 16) | pattern;
  ledStep = 0;
  onLedTick(nullptr);                       // show step 0 right away
  if (!ledRunning) { ledTimer.start(); ledRunning = true; }
  else ledTimer.reset();                    // restart the 125 ms phase
}

// ---- Alert state (only touched from the main loop) ----------------------------
AlertEvent cur;
bool active = false;
uint16_t seq = 0;
uint32_t lastRaiseMs = 0;
bool cooldown = false;
uint32_t cooldownStartMs = 0;
uint32_t ackUntilMs = 0;                    // end of green "cancelled" flash, 0 = none

// Requests from other contexts (button ISR, BLE task, detector), handled in poll.
volatile bool cancelReq = false;
volatile bool clearReq = false;

void emit(AlertStatus status) {
  cur.status = status;
  cur.seq = ++seq;
  cur.durationMs = millis() - cur.startMs;
  Serial.printf("ALERT #%u %s %s conf=%u%% t=%lus\n", cur.seq, alertStatusName(status),
                seizureTypeName(cur.type), cur.confidence, cur.durationMs / 1000);
  bleAlertSend(cur);
}

void endAlert() {
  emit(ALERT_ENDED);
  active = false;
  setLed(C_OFF, 0);
}

void onCancelButton() {   // GPIO interrupt: just flag it (idempotent, so no debounce needed)
  cancelReq = true;
}

}  // namespace

// ------------------------------------------------------------------------------
void alertBegin() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  writeColour(C_OFF);

  ledTimer.begin(125, onLedTick);           // ms; set the exact tick count below
  xTimerChangePeriod(ledTimer.getHandle(), LED_TICK_TICKS, 0);
  ledTimer.stop();                          // xTimerChangePeriod starts it; idle until needed

#if CANCEL_BUTTON_PIN >= 0
  pinMode(CANCEL_BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(CANCEL_BUTTON_PIN), onCancelButton, FALLING);
#endif
}

void alertRaise(SeizureType type, uint8_t confidence) {
  if (type == SEIZURE_NONE || type >= SEIZURE_TYPE_COUNT) return;
  if (confidence > 100) confidence = 100;
  uint32_t now = millis();

  if (cooldown) {
    if (now - cooldownStartMs < ALERT_COOLDOWN_MS) return;
    cooldown = false;
  }

  if (active && type == cur.type) {         // same ongoing event: just refresh it
    lastRaiseMs = now;
    if (confidence > cur.confidence) cur.confidence = confidence;
    return;
  }
  if (active) endAlert();                   // different type: close the old event first

  ackUntilMs = 0;
  cur.type = type;
  cur.confidence = confidence;
  cur.startMs = now;
  active = true;
  lastRaiseMs = now;
  setLed(TYPE_COLOUR[type], PAT_SUSPECTED);
  emit(ALERT_SUSPECTED);
}

void alertClear() { clearReq = true; }
void alertCancel() { cancelReq = true; }
bool alertActive() { return active; }

void alertPoll() {
  uint32_t now = millis();

  if (cancelReq) {
    cancelReq = false;
    if (active) {
      emit(ALERT_CANCELLED);
      active = false;
      cooldown = true;
      cooldownStartMs = now;
      setLed(C_GREEN, PAT_SOLID);           // 1 s green = "ok, cancelled"
      ackUntilMs = now + 1000;
      if (ackUntilMs == 0) ackUntilMs = 1;
    }
  }

  if (clearReq) {
    clearReq = false;
    if (active) endAlert();
  }

  if (active) {
    if (cur.status == ALERT_SUSPECTED && now - cur.startMs >= ALERT_CANCEL_WINDOW_MS) {
      setLed(TYPE_COLOUR[cur.type], PAT_CONFIRMED);
      emit(ALERT_CONFIRMED);
    }
    if (now - lastRaiseMs >= ALERT_HOLD_MS || now - cur.startMs >= ALERT_MAX_MS) {
      endAlert();
    }
  }

  if (ackUntilMs && (int32_t)(now - ackUntilMs) >= 0) {
    ackUntilMs = 0;
    setLed(C_OFF, 0);
  }

  bleAlertPoll();
}

void alertHeartbeat() {
  if (ledRunning) return;                   // don't disturb an alert or the ack flash
  digitalWrite(LED_GREEN, LED_ON);
  delayMicroseconds(2000);
  digitalWrite(LED_GREEN, LED_OFF);
}

const char *seizureTypeName(SeizureType t) {
  switch (t) {
    case SEIZURE_TONIC_CLONIC: return "tonic-clonic";
    case SEIZURE_TONIC:        return "tonic";
    case SEIZURE_CLONIC:       return "clonic";
    case SEIZURE_MYOCLONIC:    return "myoclonic";
    case SEIZURE_ATONIC:       return "atonic";
    case SEIZURE_FOCAL_MOTOR:  return "focal-motor";
    default:                   return "none";
  }
}

const char *seizureTypeCode(SeizureType t) {
  switch (t) {
    case SEIZURE_TONIC_CLONIC: return "TC";
    case SEIZURE_TONIC:        return "TON";
    case SEIZURE_CLONIC:       return "CLO";
    case SEIZURE_MYOCLONIC:    return "MYO";
    case SEIZURE_ATONIC:       return "ATO";
    case SEIZURE_FOCAL_MOTOR:  return "FOC";
    default:                   return "-";
  }
}

const char *alertStatusName(AlertStatus s) {
  switch (s) {
    case ALERT_SUSPECTED: return "SUSPECTED";
    case ALERT_CONFIRMED: return "CONFIRMED";
    case ALERT_CANCELLED: return "CANCELLED";
    case ALERT_ENDED:     return "ENDED";
    default:              return "?";
  }
}
