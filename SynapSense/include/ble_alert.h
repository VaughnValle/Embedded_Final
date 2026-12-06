#pragma once
#include "alert.h"

// ============================================================================
// BLE "SynapSense Alert" GATT service (Adafruit Bluefruit, no phone app needed:
// use nRF Connect or LightBlue). All characteristics require an encrypted link,
// so the phone pairs + bonds the first time it subscribes or writes; bonds are
// kept in flash and the phone reconnects without re-pairing.
//
//  Service 0xFFF0
//   0xFFF1  Event       READ | NOTIFY   12-byte binary packet (below)
//   0xFFF2  Control     WRITE           commands from the phone (below)
//   0xFFF3  Event text  READ | NOTIFY   same event as short UTF-8, e.g. "#3 TC 87% CONF"
//
// Event packet (little-endian, 12 bytes, fits the default 20-byte payload):
//   off size field
//    0   2   seq         packet counter (gaps = missed packets)
//    2   1   type        SeizureType   (1 TC, 2 tonic, 3 clonic, 4 myoclonic, 5 atonic, 6 focal motor)
//    3   1   status      AlertStatus   (1 suspected, 2 confirmed, 3 cancelled, 4 ended)
//    4   1   confidence  0-100 %
//    5   1   flags       bit0 = timestamp is Unix time (phone set the clock), else seconds since boot
//                        bit1 = packet was queued while no phone was subscribed (late delivery)
//    6   4   timestamp   event start time, seconds
//   10   2   duration    seconds since the event started
//
// Control commands (write hex in nRF Connect):
//   01                   cancel / acknowledge the current alert
//   02 tt tt tt tt       set clock: Unix time, uint32 little-endian
//   03 TT CC             simulate a detection: type TT, confidence CC (0x00-0x64)
//   04                   end the current alert (as if the detector cleared it)
//
// Events raised while no phone is connected/subscribed are kept (last
// BLE_BACKLOG of them) and delivered as soon as a phone subscribes again.
// ============================================================================

void bleAlertBegin();
void bleAlertSend(const AlertEvent &e);   // called by the alert module
void bleAlertPoll();                      // flush backlog + handle phone commands (main loop)
bool bleAlertSubscribed();
