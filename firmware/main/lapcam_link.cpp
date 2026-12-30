// lapcam cameras on the same network, through lapcam's "beacon" (lapcam docs/beacon.md):
//  - Each camera broadcasts its state as one JSON every few seconds (UDP 47474). They are passed
//    on to the phone as they come (BLE live kind 'c'), so the page knows which cameras there are.
//  - A camera takes a few fixed commands (UDP 47475, no password). The page can ask for one of
//    them, flipping the picture; the camera's answer goes to the phone the same way.
// The dongle only relays: it sends nothing but that one kind of command, to an address the
// phone names.

#include <atomic>
#include <cstdio>
#include <cstring>

#include "app.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

static const char* TAG = "lapcam";

static constexpr uint16_t kBeaconPort = 47474;
static constexpr uint16_t kCommandPort = 47475;
static constexpr uint32_t kResendMs = 700;
static constexpr int kTries = 3;

// The command being sent (one at a time). Guarded by `lock`.
static SemaphoreHandle_t lock;
static struct {
  bool active;
  char json[160];
  char id[20];
  uint32_t addr;
  int tries;
  int64_t sentAtUs;
} pending;

static void linkTask(void*) {
  int sock = -1;
  static char buf[1024];
  for (;;) {
    if (sock < 0) {
      sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
      sockaddr_in me = {};
      me.sin_family = AF_INET;
      me.sin_port = htons(kBeaconPort);
      me.sin_addr.s_addr = htonl(INADDR_ANY);
      const timeval tv = {.tv_sec = 0, .tv_usec = 200000};
      if (sock < 0 || bind(sock, reinterpret_cast<sockaddr*>(&me), sizeof(me)) != 0 ||
          setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) != 0) {
        ESP_LOGW(TAG, "cannot listen on UDP %u", kBeaconPort);
        if (sock >= 0) close(sock);
        sock = -1;
        vTaskDelay(pdMS_TO_TICKS(5000));
        continue;
      }
    }
    const int n = recvfrom(sock, buf, sizeof(buf) - 1, 0, nullptr, nullptr);
    if (n > 0) {
      buf[n] = '\0';
      const bool beacon = strstr(buf, "\"type\":\"lapcam-beacon\"") != nullptr;
      const bool result = strstr(buf, "\"type\":\"lapcam-command-result\"") != nullptr;
      if (result) {
        xSemaphoreTake(lock, portMAX_DELAY);
        if (pending.active && strstr(buf, pending.id)) pending.active = false;
        xSemaphoreGive(lock);
      }
      if (beacon || result) app::bleLive('c', buf, n);
    }
    // (Re)send the pending command; the camera does not run the same id twice.
    bool gaveUp = false;
    xSemaphoreTake(lock, portMAX_DELAY);
    const int64_t now = esp_timer_get_time();
    if (pending.active && (pending.tries == 0 || now - pending.sentAtUs >= kResendMs * 1000LL)) {
      if (pending.tries >= kTries) {
        pending.active = false;
        gaveUp = true;
      } else {
        sockaddr_in to = {};
        to.sin_family = AF_INET;
        to.sin_port = htons(kCommandPort);
        to.sin_addr.s_addr = pending.addr;
        sendto(sock, pending.json, strlen(pending.json), 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
        pending.tries++;
        pending.sentAtUs = now;
      }
    }
    xSemaphoreGive(lock);
    if (gaveUp) app::reply("ERR the camera did not answer");
  }
}

// "<ip> <vflip|hflip>=<true|false|toggle>". Returns an error message, or nullptr once it is queued.
const char* app::camImage(const char* args) {
  char ip[20], key[8], value[8];
  if (sscanf(args, "%19s %7[a-z]=%7[a-z]", ip, key, value) != 3) return "usage: cam-image <ip> <vflip|hflip>=<true|false|toggle>";
  ip4_addr_t addr;
  if (!ip4addr_aton(ip, &addr) || addr.addr == 0 || addr.addr == IPADDR_BROADCAST) return "not a camera's address";
  if (strcmp(key, "vflip") != 0 && strcmp(key, "hflip") != 0) return "only vflip or hflip";
  const bool toggle = strcmp(value, "toggle") == 0;
  if (!toggle && strcmp(value, "true") != 0 && strcmp(value, "false") != 0) return "true, false or toggle";
  xSemaphoreTake(lock, portMAX_DELAY);
  const char* err = nullptr;
  if (pending.active) {
    err = "busy with the last command";
  } else {
    snprintf(pending.id, sizeof(pending.id), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
    snprintf(pending.json, sizeof(pending.json),
             "{\"type\":\"lapcam-command\",\"v\":1,\"id\":\"%s\",\"cmd\":\"image\",\"args\":{\"%s\":%s%s%s}}", pending.id, key,
             toggle ? "\"" : "", value, toggle ? "\"" : "");
    pending.addr = addr.addr;
    pending.tries = 0;
    pending.active = true;
  }
  xSemaphoreGive(lock);
  return err;
}

void app::lapcamStart() {
  lock = xSemaphoreCreateMutex();
  xTaskCreate(linkTask, "lapcam", 4096, nullptr, 3, nullptr);
}
