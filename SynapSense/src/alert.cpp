#include <Arduino.h>
#include "ble_alert.h"
#include "config.h"

extern void cancelWarning();

static AlertEvent event = {};
static bool active = false;
static bool simulated = false;
static uint16_t seq = 0;

static void send(AlertStatus status) {
    event.status = status;
    event.seq = ++seq;
    event.durationMs = millis() - event.startMs;
    bleAlertSend(event);
}

void detectorEvent(AlertStatus status, int confidence) {
    if (status == ALERT_SUSPECTED) {
        if (active) {
            send(ALERT_ENDED);
        }

        //Generalized tonic-clonic and focal-to-bilateral tonic-clonic
        //Onset can't be determined using IMU data alone
        event.type = SEIZURE_TONIC_CLONIC;
        event.startMs = millis();
        event.confidence = constrain(confidence, 0, 100);

        active = true;
        simulated = false;

        send(status);
    }
    else if (active && !simulated) {
        if (status == ALERT_CONFIRMED) {
            event.confidence = constrain(confidence, 0, 100);
        }

        send(status);

        if (status == ALERT_ENDED || status == ALERT_CANCELLED) {
            active = false;
        }
    }
}

void alertBegin() {}

void alertHeartbeat() {}

bool alertActive() {
    return active;
}

//Simulated event for BLE testing
void alertRaise(SeizureType type, uint8_t confidence) {
    if (active || type != SEIZURE_TONIC_CLONIC) {
        return;
    }

    event.type = type;
    event.confidence = min((int)confidence, 100);
    event.startMs = millis();

    active = true;
    simulated = true;

    Serial.println("TEST: simulated BLE event");
    send(ALERT_SUSPECTED);
}

void alertCancel() {
    if (!active) {
        return;
    }

    if (!simulated && event.status != ALERT_SUSPECTED) {
        return;
    }

    send(ALERT_CANCELLED);
    active = false;

    if (!simulated) {
        cancelWarning();
    }
}

void alertClear() {
    if (active && simulated) {
        send(ALERT_ENDED);
        active = false;
    }
}

void alertPoll() {
    bleAlertPoll();

    if (active && simulated) {
        uint32_t elapsed = millis() - event.startMs;

        if (elapsed >= ALERT_HOLD_MS) {
            alertClear();
        }
        else if (elapsed >= ALERT_CANCEL_WINDOW_MS && event.status == ALERT_SUSPECTED) {
            send(ALERT_CONFIRMED);
        }
    }
}

const char *seizureTypeName(SeizureType t) {
    if (t == SEIZURE_TONIC_CLONIC) {
        return "tonic-clonic-like motion";
    }
    else {
        return "unclassified";
    }
}

const char *seizureTypeCode(SeizureType t) {
    if (t == SEIZURE_TONIC_CLONIC) {
        return "TC";
    }
    else {
        return "UNK";
    }
}

const char *alertStatusName(AlertStatus s) {
    switch (s) {
        case ALERT_SUSPECTED:
            return "SUSPECTED";
        case ALERT_CONFIRMED:
            return "CONFIRMED";
        case ALERT_CANCELLED:
            return "CANCELLED";
        case ALERT_ENDED:
            return "ENDED";
        default:
            return "?";
    }
}
