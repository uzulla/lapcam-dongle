// lapcam cameras on the same network, through lapcam's "beacon" (lapcam docs/beacon.md):
//  - Each camera broadcasts its state as one JSON every few seconds (UDP 47474). They are passed
//    on to the phone as they come (BLE live kind 'c'), so the page knows which cameras there are.
//  - A camera takes a few fixed commands (UDP 47475, no password). The page can ask for one of
//    them, flipping the picture; the camera's answer goes to the phone the same way.
//  - A still picture (the page asks with `cam-shot`): the dongle signs in to the camera's web
//    API with the password kept in NVS, fetches /api/snapshot.jpg (1280x720, about 80 kB) and
//    shrinks it while it arrives to 1/8 (160x90, grey), which goes to the phone row by row
//    (BLE live kind 'p'): enough to see where the camera points and which way up it is.
// The dongle sends nothing but these, to an address the phone names.

#include <atomic>
#include <cstdio>
#include <cstring>

#include "app.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "rom/tjpgd.h"

static const char* TAG = "lapcam";

static constexpr uint16_t kBeaconPort = 47474;
static constexpr uint16_t kCommandPort = 47475;
static constexpr uint32_t kResendMs = 700;
static constexpr int kTries = 3;
static constexpr int kAnswerRetries = 12;  // 25 ms apart: the answer to the phone, when BLE is busy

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

// ---------------------------------------------------------------------------
// Still picture

static char shotIp[20];              // "" = none asked for. Guarded by `lock`.
static char session[80];             // the camera's session cookie value, and whose it is
static char sessionIp[20];

static bool loadPassword(char* out, size_t size) {
  nvs_handle_t h;
  out[0] = '\0';
  if (nvs_open("cam", NVS_READONLY, &h) != ESP_OK) return false;
  size_t len = size;
  const bool ok = nvs_get_str(h, "pass", out, &len) == ESP_OK && out[0];
  nvs_close(h);
  return ok;
}

const char* app::camPassword(const char* password) {
  if (strlen(password) > 64) return "the password is too long";
  nvs_handle_t h;
  if (nvs_open("cam", NVS_READWRITE, &h) != ESP_OK) return "nvs open failed";
  esp_err_t err = password[0] ? nvs_set_str(h, "pass", password) : nvs_erase_key(h, "pass");
  if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
  if (err == ESP_OK) err = nvs_commit(h);
  nvs_close(h);
  xSemaphoreTake(lock, portMAX_DELAY);
  session[0] = '\0';
  xSemaphoreGive(lock);
  return err == ESP_OK ? nullptr : "nvs write failed";
}

const char* app::camShot(const char* ip) {
  ip4_addr_t addr;
  if (strlen(ip) >= sizeof(shotIp) || !ip4addr_aton(ip, &addr) || addr.addr == 0 || addr.addr == IPADDR_BROADCAST) {
    return "usage: cam-shot <ip>";
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  const bool busy = shotIp[0] != '\0';
  if (!busy) strlcpy(shotIp, ip, sizeof(shotIp));
  xSemaphoreGive(lock);
  return busy ? "busy with the last picture" : nullptr;
}

static esp_err_t onLoginEvent(esp_http_client_event_t* e) {
  static const char kName[] = "lapcam_session=";
  if (e->event_id == HTTP_EVENT_ON_HEADER && strcasecmp(e->header_key, "Set-Cookie") == 0 &&
      strncmp(e->header_value, kName, sizeof(kName) - 1) == 0) {
    const char* v = e->header_value + sizeof(kName) - 1;
    const size_t n = strcspn(v, ";");
    if (n < sizeof(session)) {
      memcpy(session, v, n);
      session[n] = '\0';
    }
  }
  return ESP_OK;
}

// Signs in. Returns an error message, or nullptr with `session` set.
static const char* signIn(const char* ip) {
  char pass[65];
  if (!loadPassword(pass, sizeof(pass))) return "no camera password saved";
  char url[48], body[160];
  snprintf(url, sizeof(url), "http://%s/api/login", ip);
  size_t n = snprintf(body, sizeof(body), "{\"password\":\"");
  for (const char* p = pass; *p && n < sizeof(body) - 8; p++) {
    if (*p == '"' || *p == '\\') body[n++] = '\\';
    body[n++] = *p;
  }
  n += snprintf(body + n, sizeof(body) - n, "\"}");
  session[0] = '\0';
  esp_http_client_config_t cfg = {};
  cfg.url = url;
  cfg.method = HTTP_METHOD_POST;
  cfg.timeout_ms = 8000;  // the camera takes a moment to check a password
  cfg.event_handler = onLoginEvent;
  esp_http_client_handle_t c = esp_http_client_init(&cfg);
  if (!c) return "out of memory";
  esp_http_client_set_header(c, "Content-Type", "application/json");
  esp_http_client_set_post_field(c, body, n);
  const esp_err_t err = esp_http_client_perform(c);
  const int status = esp_http_client_get_status_code(c);
  esp_http_client_cleanup(c);
  // The status counts even when the connection ended untidily after it.
  if (status == 401) return "the camera refused the password";
  if (status == 429) return "too many wrong passwords; wait a minute";
  if (status <= 0 && err != ESP_OK) return "cannot reach the camera";
  if (status != 200 || !session[0]) return "sign-in failed";
  strlcpy(sessionIp, ip, sizeof(sessionIp));
  return nullptr;
}

struct Shot {
  esp_http_client_handle_t http;
  uint8_t* grey;
  unsigned w, h;
};

static UINT jpegIn(JDEC* jd, BYTE* buf, UINT n) {
  Shot* s = static_cast<Shot*>(jd->device);
  UINT got = 0;
  BYTE skip[64];
  while (got < n) {
    const UINT want = buf ? n - got : (n - got < sizeof(skip) ? n - got : sizeof(skip));
    const int r = esp_http_client_read(s->http, reinterpret_cast<char*>(buf ? buf + got : skip), want);
    if (r <= 0) break;
    got += r;
  }
  return got;
}

static UINT jpegOut(JDEC* jd, void* bitmap, JRECT* r) {
  Shot* s = static_cast<Shot*>(jd->device);
  const uint8_t* rgb = static_cast<const uint8_t*>(bitmap);
  for (unsigned y = r->top; y <= r->bottom; y++) {
    for (unsigned x = r->left; x <= r->right; x++, rgb += 3) {
      if (x < s->w && y < s->h) s->grey[y * s->w + x] = (rgb[0] * 77 + rgb[1] * 150 + rgb[2] * 29) >> 8;
    }
  }
  return 1;
}

// Fetches and shrinks the picture, then sends it. Returns an error message, or nullptr.
// `expired` is set when the camera wants a new sign-in.
static const char* fetchShot(const char* ip, bool& expired) {
  static constexpr size_t kPool = 3100;  // tjpgd's work area
  expired = false;
  char url[56], cookie[100];
  snprintf(url, sizeof(url), "http://%s/api/snapshot.jpg", ip);
  snprintf(cookie, sizeof(cookie), "lapcam_session=%s", session);
  esp_http_client_config_t cfg = {};
  cfg.url = url;
  cfg.timeout_ms = 6000;
  Shot shot = {};
  shot.http = esp_http_client_init(&cfg);
  if (!shot.http) return "out of memory";
  esp_http_client_set_header(shot.http, "Cookie", cookie);
  const char* err = nullptr;
  void* pool = nullptr;
  if (esp_http_client_open(shot.http, 0) != ESP_OK || esp_http_client_fetch_headers(shot.http) < 0) {
    err = "cannot reach the camera";
  } else if (const int status = esp_http_client_get_status_code(shot.http); status == 401) {
    expired = true;
    err = "sign in again";
  } else if (status != 200) {
    err = "the camera has no picture now";
  } else if (!(pool = malloc(kPool))) {
    err = "out of memory";
  } else {
    JDEC jd;
    if (jd_prepare(&jd, jpegIn, pool, kPool, &shot) != JDR_OK) {
      err = "not a picture the dongle can read";
    } else {
      shot.w = jd.width >> 3;
      shot.h = jd.height >> 3;
      if (!shot.w || !shot.h || shot.w > 320 || shot.h > 240) {
        err = "the picture has an unexpected size";
      } else if (!(shot.grey = static_cast<uint8_t*>(calloc(shot.w, shot.h)))) {
        err = "out of memory";
      } else if (jd_decomp(&jd, jpegOut, 3) != JDR_OK) {  // 3: 1/8
        err = "the picture was cut short";
      }
    }
  }
  free(pool);
  esp_http_client_close(shot.http);
  esp_http_client_cleanup(shot.http);
  // One row a message: width, height, row (16 bits each, little-endian), then the row's pixels.
  for (unsigned y = 0; !err && y < shot.h; y++) {
    static char msg[6 + 320];
    const uint16_t head[3] = {static_cast<uint16_t>(shot.w), static_cast<uint16_t>(shot.h), static_cast<uint16_t>(y)};
    memcpy(msg, head, 6);
    memcpy(msg + 6, shot.grey + y * shot.w, shot.w);
    int tries = 0;
    while (!app::bleLive('p', msg, 6 + shot.w)) {
      if (++tries > 40) {
        err = "the phone is not taking the picture";
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(25));  // the notification queue is full: let it drain
    }
  }
  if (!err) app::reply("OK picture %ux%u", shot.w, shot.h);
  free(shot.grey);
  return err;
}

static void takeShot(const char* ip) {
  const char* err = nullptr;
  if (!session[0] || strcmp(sessionIp, ip) != 0) err = signIn(ip);
  bool expired = false;
  if (!err) err = fetchShot(ip, expired);
  if (expired) {
    err = signIn(ip);
    if (!err) err = fetchShot(ip, expired);
  }
  if (err) app::reply("ERR %s", err);
}

// ---------------------------------------------------------------------------

static std::atomic<int64_t> lastBeaconUs{0};
int64_t app::lapcamSeenUs() { return lastBeaconUs; }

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
      bool answer = false;  // the answer to the command the phone sent through us
      if (result) {
        xSemaphoreTake(lock, portMAX_DELAY);
        if (pending.active && strstr(buf, pending.id)) {
          pending.active = false;
          answer = true;
        }
        xSemaphoreGive(lock);
      }
      if (beacon) lastBeaconUs = esp_timer_get_time();
      if (beacon || result) {
        // A beacon comes again in a few seconds; the answer comes once, and the page only
        // learns from it that the camera could not save the flip. So try it again for a
        // moment while the notification queue is full (the page drops a half-sent message).
        int retries = 0;
        bool sent = app::bleLive('c', buf, n);
        while (!sent && answer && retries++ < kAnswerRetries) {
          vTaskDelay(pdMS_TO_TICKS(25));
          sent = app::bleLive('c', buf, n);
        }
        if (!sent && answer) ESP_LOGW(TAG, "the camera's answer did not reach the phone");
      }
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

    char ip[sizeof(shotIp)];
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(ip, shotIp, sizeof(ip));
    xSemaphoreGive(lock);
    if (ip[0]) {
      takeShot(ip);
      xSemaphoreTake(lock, portMAX_DELAY);
      shotIp[0] = '\0';
      xSemaphoreGive(lock);
    }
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
  xTaskCreate(linkTask, "lapcam", 8192, nullptr, 3, nullptr);
}
