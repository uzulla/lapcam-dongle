// What main.cpp (Wi-Fi, BLE, RaceBox) and obd_task.cpp (CAN, OBD-II) use of each other.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace app {

// Broadcasts one datagram to `port` on the joined network and, while a station is connected, on our own AP.
// Never blocks; a datagram that cannot go out now is dropped.
void sendUdp(uint16_t port, const char* buf, size_t len);

enum class Led { Connected, Active };
void setLed(Led led, bool on);

enum class ObdState : uint8_t {
  Listening,     // checking the bus before sending anything
  WrongBitrate,  // the bus is busy at another bitrate: staying silent
  NoAnswer,      // no ECU answers (not plugged in, or ignition off)
  Running,       // polling an ECU
};

struct ObdStatus {
  ObdState state;
  uint32_t ecu;        // CAN id the ECU answers with, 0 = none
  uint32_t canFrames;  // frames seen on the bus since boot
  uint32_t busErrors;
  uint32_t responses;
  uint32_t timeouts;
  uint32_t messages;   // "obd" datagrams sent
  int battMv;          // supply voltage at the OBD connector (pin 16), -1 = not measured yet
};

void obdStart();
ObdStatus obdStatus();
const char* obdStateName(ObdState s);

}  // namespace app
