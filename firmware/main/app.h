// What main.cpp (Wi-Fi, BLE, RaceBox) and obd_task.cpp (CAN, OBD-II) use of each other.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace app {

// Broadcasts one datagram to `port` on the joined network and, while a station is connected, on our own AP.
// Never blocks; a datagram that cannot go out now is dropped.
void sendUdp(uint16_t port, const char* buf, size_t len);

// Sends a message to the phone page over BLE, if one is connected and listening. `kind`: 'o' obd,
// 'r' racebox, 's' status (JSON, the same as the datagrams; obd and racebox are thinned out to a
// few a second), 'l' one line of console output. Callable from any task.
bool bleLive(char kind, const char* buf, size_t len);
// printf-style line to the serial console and to the phone page.
void reply(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

// When a lapcam camera's beacon was last received (esp_timer time, µs); 0 = never. For the LED.
int64_t lapcamSeenUs();

enum class ObdState : uint8_t {
  Listening,     // nothing useful seen yet (with a car profile), or checking the bus before sending
  WrongBitrate,  // the bus is busy at another bitrate: staying silent
  NoAnswer,      // no ECU answers (not plugged in, or ignition off)
  Running,       // getting values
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
  const char* car;     // car profile in use, "" = OBD-II polling
};

// Chooses the car profile ("" = none: OBD-II polling), saves it and switches at once.
// Returns an error message, or nullptr.
const char* carSet(const char* name);
// Prints the profiles this firmware knows, one "CAR ..." line each.
void carList();
// Listens for a few seconds and prints every CAN id seen ("SURVEY ..." lines, then "SURVEY done").
void canSurvey();
// Starts the fuel and distance totals from zero.
void fuelReset();
// lapcam cameras on the network (lapcam_link.cpp): passes their beacons on to the phone, and
// sends one a picture-flip command ("<ip> <vflip|hflip>=<true|false|toggle>").
void lapcamStart();
const char* camImage(const char* args);
// The cameras' sign-in password, kept in NVS ("" forgets it), and a small still picture of what
// a camera sees now, sent to the phone row by row (BLE live kind 'p').
const char* camPassword(const char* password);
const char* camShot(const char* ip);
// A camera's SD recording and YouTube streaming, through its web API (the same password):
// camState asks how things are, camSet ("<ip> <rec|rec-auto|live|live-auto>=<on|off>") starts or
// stops one, or sets whether it starts when the camera boots, and then asks. The state goes to
// the phone as {"type":"dongle-cam-state","ip":..,"rec":..,"rec_auto":..,"sd":..,"live":..,
// "live_auto":..,"live_configured":..} (BLE live kind 'c'; a member is left out when unknown),
// followed by an "OK camera ..." line; an "ERR cam-ctl: ..." line when it did not work.
const char* camState(const char* ip);
const char* camSet(const char* args);

void obdStart();
ObdStatus obdStatus();
const char* obdStateName(ObdState s);

}  // namespace app
