// BLE alert service. Protocol is documented in include/ble_alert.h.
// Follows the course guide: Adafruit Bluefruit from the nRF52 core (no ArduinoBLE),
// custom 16-bit service 0xFFF0 with notify characteristics.
#include <Arduino.h>
#include <bluefruit.h>
#include <string.h>
#include "config.h"
#include "ble_alert.h"

namespace {

struct __attribute__((packed)) EventPacket {
  uint16_t seq;
  uint8_t type;
  uint8_t status;
  uint8_t confidence;
  uint8_t flags;
  uint32_t timestamp;
  uint16_t duration;
};
static_assert(sizeof(EventPacket) == 12, "event packet must stay 12 bytes");

constexpr uint8_t FLAG_UNIX_TIME = 0x01;
constexpr uint8_t FLAG_LATE      = 0x02;

BLEService        alertService(0xFFF0);
BLECharacteristic eventChr(0xFFF1);
BLECharacteristic controlChr(0xFFF2);
BLECharacteristic textChr(0xFFF3);

// Clock: phone writes Unix time; we keep the Unix time of millis() == 0.
bool clockSet = false;
uint32_t unixAtBoot = 0;

// Events waiting for a subscriber (ring buffer, oldest dropped when full).
EventPacket backlog[BLE_BACKLOG];
uint8_t blHead = 0, blCount = 0;

// Last command written by the phone. The write callback runs in the Bluefruit
// task, so it only copies the bytes; bleAlertPoll() acts on them in the main loop.
volatile bool cmdPending = false;
uint8_t cmdBuf[8];
uint8_t cmdLen = 0;

int formatText(const EventPacket &p, char *out, size_t n) {
  static const char *ST[] = {"?", "SUSP", "CONF", "CANC", "END"};
  const char *st = p.status <= 4 ? ST[p.status] : "?";
  // Longest case "#65535 FOC 100% CANC" = 20 chars: fits a default-MTU notification.
  return snprintf(out, n, "#%u %s %u%% %s", p.seq, seizureTypeCode((SeizureType)p.type),
                  p.confidence, st);
}

bool notifyPacket(const EventPacket &p) {
  if (!Bluefruit.connected() || !eventChr.notifyEnabled()) return false;
  if (!eventChr.notify(&p, sizeof p)) return false;
  if (textChr.notifyEnabled()) {
    char txt[24];
    int len = formatText(p, txt, sizeof txt);
    textChr.notify(txt, (uint16_t)len);
  }
  return true;
}

void onControlWrite(uint16_t, BLECharacteristic *, uint8_t *data, uint16_t len) {
  if (cmdPending || len == 0) return;       // previous command not handled yet: drop
  cmdLen = len > sizeof cmdBuf ? sizeof cmdBuf : len;
  memcpy(cmdBuf, data, cmdLen);
  cmdPending = true;
}

void handleCommand() {
  switch (cmdBuf[0]) {
    case 0x01:
      Serial.println("BLE: cancel from phone");
      alertCancel();
      break;
    case 0x02:
      if (cmdLen >= 5) {
        uint32_t t;
        memcpy(&t, &cmdBuf[1], 4);
        unixAtBoot = t - millis() / 1000;
        clockSet = true;
        Serial.printf("BLE: clock set, unix=%lu\n", t);
      }
      break;
    case 0x03:
      if (cmdLen >= 3) {
        Serial.println("BLE: simulated detection from phone");
        alertRaise((SeizureType)cmdBuf[1], cmdBuf[2]);
      }
      break;
    case 0x04:
      Serial.println("BLE: clear from phone");
      alertClear();
      break;
    default:
      Serial.printf("BLE: unknown command 0x%02X\n", cmdBuf[0]);
  }
}

void onConnect(uint16_t) {
  digitalWrite(LED_BLUE, HIGH);             // blue LED off when connected
  Serial.println("BLE: phone connected (subscribe to FFF1/FFF3 to get alerts)");
}

void onDisconnect(uint16_t, uint8_t reason) {
  digitalWrite(LED_BLUE, LOW);              // blue LED on when disconnected
  Serial.printf("BLE: disconnected, reason 0x%02X\n", reason);
}

}  // namespace

void bleAlertBegin() {
  Bluefruit.autoConnLed(false);             // the RGB LED is ours; the conn LED also wastes power
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName(BLE_DEVICE_NAME);
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);
  // 100-200 ms connection interval: alerts are rare, so favour low radio duty.
  Bluefruit.Periph.setConnInterval(80, 160);   // units of 1.25 ms

  alertService.begin();

  // Encrypted read => the CCCD (subscribe) also needs encryption, which makes the
  // phone pair/bond before it can receive notifications.
  eventChr.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  eventChr.setPermission(SECMODE_ENC_NO_MITM, SECMODE_NO_ACCESS);
  eventChr.setFixedLen(sizeof(EventPacket));
  eventChr.setUserDescriptor("Seizure event");
  eventChr.begin();
  EventPacket empty = {};
  eventChr.write(&empty, sizeof empty);

  controlChr.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  controlChr.setPermission(SECMODE_NO_ACCESS, SECMODE_ENC_NO_MITM);
  controlChr.setMaxLen(sizeof cmdBuf);
  controlChr.setUserDescriptor("Control");
  controlChr.setWriteCallback(onControlWrite);
  controlChr.begin();

  textChr.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  textChr.setPermission(SECMODE_ENC_NO_MITM, SECMODE_NO_ACCESS);
  textChr.setMaxLen(20);
  textChr.setUserDescriptor("Event text");
  textChr.begin();
  textChr.write("no events");

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(alertService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  // Fast (20 ms) for 30 s after boot/disconnect so the phone reconnects quickly,
  // then slow (~1 s) to save power while waiting.
  Bluefruit.Advertising.setInterval(32, 1600);   // units of 0.625 ms
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  digitalWrite(LED_BLUE, LOW);              // blue LED on while waiting for connection

  Serial.printf("BLE: advertising as %s (service FFF0)\n", BLE_DEVICE_NAME);
}

void bleAlertSend(const AlertEvent &e) {
  EventPacket p;
  p.seq = e.seq;
  p.type = e.type;
  p.status = e.status;
  p.confidence = e.confidence;
  p.flags = clockSet ? FLAG_UNIX_TIME : 0;
  p.timestamp = (clockSet ? unixAtBoot : 0) + e.startMs / 1000;
  uint32_t dur = e.durationMs / 1000;
  p.duration = dur > 0xFFFF ? 0xFFFF : (uint16_t)dur;

  // Keep the latest event readable even without notifications.
  eventChr.write(&p, sizeof p);
  char txt[24];
  formatText(p, txt, sizeof txt);
  textChr.write(txt);

  if (blCount == 0 && notifyPacket(p)) return;

  // No subscriber (or older events still queued): keep it for later, in order.
  p.flags |= FLAG_LATE;
  uint8_t idx = (blHead + blCount) % BLE_BACKLOG;
  if (blCount == BLE_BACKLOG) blHead = (blHead + 1) % BLE_BACKLOG;   // drop oldest
  else blCount++;
  backlog[idx] = p;
  Serial.printf("BLE: no subscriber, event #%u queued (%u waiting)\n", p.seq, blCount);
}

void bleAlertPoll() {
  if (cmdPending) {
    handleCommand();
    cmdPending = false;
  }
  // One queued packet per call (51 Hz) so we never flood the radio buffers.
  if (blCount && notifyPacket(backlog[blHead])) {
    blHead = (blHead + 1) % BLE_BACKLOG;
    blCount--;
    if (blCount == 0) Serial.println("BLE: backlog delivered");
  }
}

bool bleAlertSubscribed() {
  return Bluefruit.connected() && eventChr.notifyEnabled();
}
