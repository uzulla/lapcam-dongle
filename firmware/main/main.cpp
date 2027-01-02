// lapcam-dongle: the information collector for lapcam, on a MeatPi WiCAN OBD (ESP32-C3).
//   RaceBox Mini (BLE)  -> UDP broadcast (JSON, same datagrams as esp32-racebox)
//   OBD-II (CAN)        -> UDP broadcast (JSON), see obd_task.cpp
// The RaceBox / Wi-Fi / BLE config part is esp32-racebox's main.cpp without its display and SD log.

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <atomic>
#include <string_view>

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_pm.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "lwip/sockets.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "ap_credentials.h"  // generated per build, see CMakeLists.txt
#include "app.h"
#include "driver/gpio.h"
#include "racebox.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char* TAG = "dongle";

// ---------------------------------------------------------------------------
// Shared state

enum class BleState { Scanning, Connecting, Connected };
static std::atomic<BleState> bleState{BleState::Scanning};
// Bumped on every new connection so the data task resets its parser.
static std::atomic<uint32_t> connGeneration{0};
static char targetName[64];

// Notification bytes are handed from the NimBLE host task to the data task here.
static StreamBufferHandle_t rxStream;
static std::atomic<uint32_t> droppedBytes{0};

static int udpSock = -1;
// Subnet broadcast address (network byte order); 0 while Wi-Fi is down.
static std::atomic<uint32_t> broadcastAddr{0};
// Same for the soft-AP subnet, and the number of stations joined to it.
static uint32_t apBroadcastAddr = 0;
static std::atomic<int> apClients{0};
static std::atomic<uint32_t> udpErrors{0};
static std::atomic<int64_t> raceboxDataUs{0};  // when RaceBox data last came in (for the LED)
static std::atomic<bool> wifiConfigured{false};  // at least one network is saved
static char wifiSsid[33];  // the network being joined or joined, "" while looking

// ---------------------------------------------------------------------------
// UDP

static void sendUdpTo(uint32_t addr, uint16_t port, const char* buf, size_t len) {
  sockaddr_in to = {};
  to.sin_family = AF_INET;
  to.sin_port = htons(port);
  to.sin_addr.s_addr = addr;
  // Never block: a datagram that cannot go out now is stale anyway.
  if (sendto(udpSock, buf, len, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&to), sizeof(to)) < 0) {
    udpErrors++;
  }
}

// To the joined Wi-Fi network (STA) and, while someone is connected to our own AP, to the AP subnet.
// Called from the data task (RaceBox, status) and the OBD task; lwIP sockets may be shared between tasks.
void app::sendUdp(uint16_t port, const char* buf, size_t len) {
  if (udpSock < 0) return;
  if (const uint32_t addr = broadcastAddr) sendUdpTo(addr, port, buf, len);
  if (apClients > 0 && apBroadcastAddr) sendUdpTo(apBroadcastAddr, port, buf, len);
}


// ---------------------------------------------------------------------------
// Wi-Fi. Up to kMaxNets networks are remembered (NVS namespace "wifi", keys "n0".."n7", each
// "<ssid>\t<password>"), so the same dongle works at home and at the track without setting it
// again. Their order is their priority, and nothing else decides (not the signal strength):
//  - When not connected, it scans and joins the first saved network that is in range; one that
//    does not let it in is skipped until every network in range has had its turn.
//  - Once connected it stays: nothing is scanned or switched while the link holds, even if a
//    network higher in the list comes into range or the list changes.
// A network that hides its SSID is not found.
// `wifi-use` overrides all this: the dongle leaves the network it is on and uses the named one
// only (in range or not, first in the list or not), until `wifi-auto` or a restart.

static constexpr int kMaxNets = 8;
struct WifiNet {
  char ssid[33];
  char pass[65];
};
static WifiNet nets[kMaxNets];
static int netCount = 0;
// Guards nets / netCount: the console, the BLE host task and the Wi-Fi event task all use them.
static SemaphoreHandle_t netsLock;
static esp_timer_handle_t wifiRetryTimer;
// The saved networks (bit = index in nets) tried without success since the last connection.
// Guarded by netsLock as well.
static uint8_t triedNets = 0;
// The network to use regardless of the order ("" = none: by priority). Not kept across a restart.
// Guarded by netsLock as well.
static char pinnedSsid[33];

static void netKey(int i, char* key) { snprintf(key, 4, "n%d", i); }

// Rewrites all slots from `nets`. Call with netsLock held.
static bool storeNets() {
  nvs_handle_t h;
  if (nvs_open("wifi", NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok = nvs_erase_all(h) == ESP_OK;
  for (int i = 0; ok && i < netCount; i++) {
    char key[4], value[sizeof(WifiNet) + 1];
    netKey(i, key);
    snprintf(value, sizeof(value), "%s\t%s", nets[i].ssid, nets[i].pass);
    ok = nvs_set_str(h, key, value) == ESP_OK;
  }
  ok = ok && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

static void loadNets() {
  nvs_handle_t h;
  netCount = 0;
  if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK) return;
  for (int i = 0; i < kMaxNets; i++) {
    char key[4], value[sizeof(WifiNet) + 1];
    size_t len = sizeof(value);
    netKey(i, key);
    if (nvs_get_str(h, key, value, &len) != ESP_OK) continue;
    char* tab = strchr(value, '\t');
    if (!tab || tab == value || tab - value > 32) continue;
    *tab = '\0';
    strlcpy(nets[netCount].ssid, value, sizeof(nets[netCount].ssid));
    strlcpy(nets[netCount].pass, tab + 1, sizeof(nets[netCount].pass));
    netCount++;
  }
  // The single network of earlier firmware (keys "ssid" / "pass"); rewritten on the next change.
  if (!netCount) {
    size_t ssidLen = sizeof(nets[0].ssid), passLen = sizeof(nets[0].pass);
    if (nvs_get_str(h, "ssid", nets[0].ssid, &ssidLen) == ESP_OK && nets[0].ssid[0]) {
      if (nvs_get_str(h, "pass", nets[0].pass, &passLen) != ESP_OK) nets[0].pass[0] = '\0';
      netCount = 1;
    }
  }
  nvs_close(h);
}

// Adds a network, or replaces the password of one already known. Returns an error message, or nullptr.
static const char* saveWifiCredentials(const char* ssid, const char* pass) {
  const size_t ssidLen = strlen(ssid);
  const size_t passLen = strlen(pass);
  if (ssidLen == 0 || ssidLen > 32) return "SSID must be 1-32 bytes";
  if (passLen > 64) return "password must be at most 64 bytes";
  if (strchr(ssid, '\t') || strchr(pass, '\t')) return "tabs are not allowed";
  xSemaphoreTake(netsLock, portMAX_DELAY);
  const char* err = nullptr;
  int i = 0;
  while (i < netCount && strcmp(nets[i].ssid, ssid) != 0) i++;
  if (i == kMaxNets) {
    err = "8 networks are saved already; delete one first";
  } else {
    strlcpy(nets[i].ssid, ssid, sizeof(nets[i].ssid));
    strlcpy(nets[i].pass, pass, sizeof(nets[i].pass));
    if (i == netCount) netCount++;
    triedNets = 0;
    if (!storeNets()) err = "nvs write failed";
  }
  xSemaphoreGive(netsLock);
  return err;
}

// Forgets one network (`ssid`), or all of them (nullptr). Returns an error message, or nullptr.
static const char* deleteWifiNetwork(const char* ssid) {
  xSemaphoreTake(netsLock, portMAX_DELAY);
  const char* err = nullptr;
  triedNets = 0;
  if (!ssid || strcmp(pinnedSsid, ssid) == 0) pinnedSsid[0] = '\0';
  if (!ssid) {
    netCount = 0;
  } else {
    int i = 0;
    while (i < netCount && strcmp(nets[i].ssid, ssid) != 0) i++;
    if (i == netCount) {
      err = "no such network";
    } else {
      for (; i + 1 < netCount; i++) nets[i] = nets[i + 1];
      netCount--;
    }
  }
  if (!err && !storeNets()) err = "nvs write failed";
  xSemaphoreGive(netsLock);
  return err;
}

// Moves a network one place up in the priority order. Returns an error message, or nullptr.
static const char* raiseWifiNetwork(const char* ssid) {
  xSemaphoreTake(netsLock, portMAX_DELAY);
  const char* err = nullptr;
  int i = 0;
  while (i < netCount && strcmp(nets[i].ssid, ssid) != 0) i++;
  if (i == netCount) {
    err = "no such network";
  } else if (i > 0) {
    const WifiNet t = nets[i - 1];
    nets[i - 1] = nets[i];
    nets[i] = t;
    triedNets = 0;
    if (!storeNets()) err = "nvs write failed";
  }
  xSemaphoreGive(netsLock);
  return err;
}

// Uses this saved network from now on, whatever the order says (nullptr: back to the order,
// staying on the network it is on). Returns an error message, or nullptr.
static const char* pinWifiNetwork(const char* ssid) {
  xSemaphoreTake(netsLock, portMAX_DELAY);
  const char* err = nullptr;
  if (!ssid) {
    pinnedSsid[0] = '\0';
  } else {
    int i = 0;
    while (i < netCount && strcmp(nets[i].ssid, ssid) != 0) i++;
    if (i == netCount) {
      err = "no such network";
    } else {
      strlcpy(pinnedSsid, ssid, sizeof(pinnedSsid));
      triedNets = 0;
    }
  }
  xSemaphoreGive(netsLock);
  return err;
}

// One "WIFI\t<ssid>\t<open|secured>[\tpinned]" line per saved network, in priority order (never the password).
static void listWifiNetworks() {
  xSemaphoreTake(netsLock, portMAX_DELAY);
  WifiNet copy[kMaxNets];
  const int n = netCount;
  memcpy(copy, nets, sizeof(copy));
  char pinned[sizeof(pinnedSsid)];
  strlcpy(pinned, pinnedSsid, sizeof(pinned));
  xSemaphoreGive(netsLock);
  for (int i = 0; i < n; i++) {
    app::reply("WIFI\t%s\t%s%s", copy[i].ssid, copy[i].pass[0] ? "secured" : "open",
               strcmp(copy[i].ssid, pinned) == 0 ? "\tpinned" : "");
  }
}

static void scheduleWifiScan(uint32_t ms) {
  esp_timer_stop(wifiRetryTimer);
  esp_timer_start_once(wifiRetryTimer, ms * 1000ULL);
}

// Looks for the saved networks; onWifiEvent joins the strongest one when the scan is done.
static void startWifiScan(void*) {
  if (!wifiConfigured || broadcastAddr != 0) return;
  if (esp_wifi_scan_start(nullptr, false) != ESP_OK) scheduleWifiScan(3000);  // busy (connecting): later
}

static void onWifiScanDone() {
  static wifi_ap_record_t found[24];
  uint16_t count = sizeof(found) / sizeof(found[0]);
  if (esp_wifi_scan_get_ap_records(&count, found) != ESP_OK) count = 0;
  wifi_config_t cfg = {};
  int pick = -1;
  bool inRange = false;
  xSemaphoreTake(netsLock, portMAX_DELAY);
  // The one that was asked for by name, whether the scan found it or not.
  bool pinned = false;
  for (int k = 0; k < netCount && pinnedSsid[0] && pick < 0; k++) {
    if (strcmp(nets[k].ssid, pinnedSsid) == 0) pick = k;
  }
  if (pick >= 0) {
    pinned = inRange = true;
  } else {
    pinnedSsid[0] = '\0';  // it is not saved any more
  }
  // Else the first one in the list that is here and has not had its turn.
  for (int k = 0; k < netCount && pick < 0; k++) {
    bool here = false;
    for (int i = 0; i < count && !here; i++) {
      here = strcmp(reinterpret_cast<const char*>(found[i].ssid), nets[k].ssid) == 0;
    }
    if (!here) continue;
    inRange = true;
    if (!(triedNets & (1 << k))) pick = k;
  }
  if (pick >= 0) {
    if (!pinned) triedNets |= 1 << pick;  // cleared again when it gives us an address
    strlcpy(reinterpret_cast<char*>(cfg.sta.ssid), nets[pick].ssid, sizeof(cfg.sta.ssid));
    strlcpy(reinterpret_cast<char*>(cfg.sta.password), nets[pick].pass, sizeof(cfg.sta.password));
  } else {
    triedNets = 0;  // every one in range has had its turn: start over after a pause
  }
  xSemaphoreGive(netsLock);
  if (pick < 0) {
    wifiSsid[0] = '\0';
    scheduleWifiScan(inRange ? 5000 : 10000);
    return;
  }
  snprintf(wifiSsid, sizeof(wifiSsid), "%s", cfg.sta.ssid);
  ESP_LOGI(TAG, "Wi-Fi connecting to \"%s\" (priority %d)", cfg.sta.ssid, pick + 1);
  if (esp_wifi_set_config(WIFI_IF_STA, &cfg) != ESP_OK || esp_wifi_connect() != ESP_OK) scheduleWifiScan(3000);
}

// We have an address: stay here. After the next drop the list is walked from the top again.
static void onWifiConnected() {
  xSemaphoreTake(netsLock, portMAX_DELAY);
  triedNets = 0;
  xSemaphoreGive(netsLock);
}

// After the saved networks changed (`changed` = the SSID that was added, changed or deleted;
// nullptr = all of them, and at start-up). The link is kept unless the change is about the
// network we are on (or joining).
static void applyWifiConfig(const char* changed) {
  xSemaphoreTake(netsLock, portMAX_DELAY);
  wifiConfigured = netCount > 0;
  xSemaphoreGive(netsLock);
  const bool busy = wifiSsid[0] != '\0';  // connected, or in the middle of joining
  if (busy && changed && strcmp(changed, wifiSsid) != 0) return;
  wifiSsid[0] = '\0';
  esp_timer_stop(wifiRetryTimer);
  if (busy) {
    esp_wifi_disconnect();  // the disconnect event starts the scan
  } else if (wifiConfigured) {
    scheduleWifiScan(200);
  } else {
    ESP_LOGW(TAG, "Wi-Fi not configured; use the phone page or tools/set-wifi.py");
  }
}

static void refreshApClients() {
  wifi_sta_list_t list;
  apClients = esp_wifi_ap_get_sta_list(&list) == ESP_OK ? list.num : 0;
}

static void onWifiEvent(void*, esp_event_base_t base, int32_t id, void* data) {
  if (base == WIFI_EVENT && (id == WIFI_EVENT_AP_STACONNECTED || id == WIFI_EVENT_AP_STADISCONNECTED)) {
    refreshApClients();
    ESP_LOGI(TAG, "AP: %d station(s) connected", apClients.load());
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    broadcastAddr = 0;
    if (wifiConfigured) scheduleWifiScan(1000);  // gone, or the password was wrong: look again
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
    onWifiScanDone();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    const auto* ev = static_cast<ip_event_got_ip_t*>(data);
    const uint32_t bcast = ev->ip_info.ip.addr | ~ev->ip_info.netmask.addr;
    broadcastAddr = bcast;
    onWifiConnected();
    ESP_LOGI(TAG, "Wi-Fi connected: " IPSTR ", broadcast " IPSTR " (RaceBox :%d, OBD :%d)",
             IP2STR(&ev->ip_info.ip), IP2STR(reinterpret_cast<const esp_ip4_addr_t*>(&bcast)),
             CONFIG_DONGLE_RACEBOX_UDP_PORT, CONFIG_DONGLE_OBD_UDP_PORT);
  }
}

static void initWifi() {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_sta();
  esp_netif_t* apNetif = esp_netif_create_default_wifi_ap();
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  // The credentials already live in our own NVS namespace; don't copy them.
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(
      esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onWifiEvent, nullptr));
  ESP_ERROR_CHECK(
      esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, onWifiEvent, nullptr));
  // AP + STA: the STA joins the configured network, the AP lets a phone or PC connect directly
  // (no router at the track). The radio has one channel, so the AP follows the STA's channel.
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
  wifi_config_t ap = {};
  strlcpy(reinterpret_cast<char*>(ap.ap.ssid), DONGLE_AP_SSID, sizeof(ap.ap.ssid));
  strlcpy(reinterpret_cast<char*>(ap.ap.password), DONGLE_AP_PASSWORD, sizeof(ap.ap.password));
  ap.ap.ssid_len = strlen(DONGLE_AP_SSID);
  ap.ap.channel = 1;
  ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
  ap.ap.max_connection = 4;
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
  esp_netif_ip_info_t apIp = {};
  if (esp_netif_get_ip_info(apNetif, &apIp) == ESP_OK) apBroadcastAddr = apIp.ip.addr | ~apIp.netmask.addr;
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_LOGI(TAG, "AP \"%s\" password \"%s\" at " IPSTR, DONGLE_AP_SSID, DONGLE_AP_PASSWORD, IP2STR(&apIp.ip));
  const esp_timer_create_args_t retry = {.callback = startWifiScan, .name = "wifi_scan"};
  ESP_ERROR_CHECK(esp_timer_create(&retry, &wifiRetryTimer));
  loadNets();
  applyWifiConfig(nullptr);

  udpSock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  const int yes = 1;
  setsockopt(udpSock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
}

// ---------------------------------------------------------------------------
// BLE central (NimBLE)

static uint8_t ownAddrType;
static uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t svcStart, svcEnd, txValHandle, cccdHandle;

// 128-bit UUIDs are stored little-endian.
static constexpr ble_uuid128_t uuid128(const uint8_t (&be)[16]) {
  ble_uuid128_t u{};
  u.u.type = BLE_UUID_TYPE_128;
  for (int i = 0; i < 16; i++) u.value[i] = be[15 - i];
  return u;
}
// 6E400001-B5A3-F393-E0A9-E50E24DCCA9E (UART service) / 6E400003-... (TX)
static const ble_uuid128_t kUartService = uuid128(
    {0x6E, 0x40, 0x00, 0x01, 0xB5, 0xA3, 0xF3, 0x93, 0xE0, 0xA9, 0xE5, 0x0E, 0x24, 0xDC, 0xCA, 0x9E});
static const ble_uuid128_t kUartTx = uuid128(
    {0x6E, 0x40, 0x00, 0x03, 0xB5, 0xA3, 0xF3, 0x93, 0xE0, 0xA9, 0xE5, 0x0E, 0x24, 0xDC, 0xCA, 0x9E});

static int onGapEvent(ble_gap_event* ev, void*);

// 7.5-15 ms interval: the device sends up to 25 messages/s, each split into
// several link-layer packets (it has no data length extension). At the 75 ms it
// picks for itself it can't keep up: its send queue fills and adds ~0.6 s of
// latency while it drops messages.
static const uint16_t kConnItvlMin = BLE_GAP_CONN_ITVL_MS(7.5);
static const uint16_t kConnItvlMax = BLE_GAP_CONN_ITVL_MS(15);
// Shortest interval the RaceBox last asked for (it asks for 20-75 ms a few
// seconds after connecting, every 30 s until satisfied, and disconnects after
// three rejections). We accept its request and then settle on this value.
static uint16_t peerItvlMin = kConnItvlMin;

// Which RaceBox: normally the first one heard. `rb-use` pins one by its name (the name carries
// the serial number, "RaceBox Mini 1254301304"); then only that one is connected to, however
// long it takes to show up. The pin is kept in NVS; `rb-auto` removes it.
// The RaceBoxes heard while scanning are remembered for a while, for `rb-list`. There is no
// scanning while one is connected, so `rb-scan` drops the link and only listens for a few
// seconds before connecting again.
struct SeenRacebox {
  char name[40];
  int8_t rssi;
  int64_t atUs;
};
static constexpr int kMaxSeenRb = 6;
static constexpr int64_t kSeenRbKeepUs = 60 * 1000000LL;
static constexpr int64_t kRbLookUs = 4 * 1000000LL;
static SemaphoreHandle_t rbLock;
static SeenRacebox seenRb[kMaxSeenRb];
static char pinnedRb[sizeof(SeenRacebox::name)];
static std::atomic<int64_t> rbLookUntilUs{0};

static void loadRaceboxPin() {
  nvs_handle_t h;
  if (nvs_open("rb", NVS_READONLY, &h) != ESP_OK) return;
  size_t len = sizeof(pinnedRb);
  if (nvs_get_str(h, "name", pinnedRb, &len) != ESP_OK) pinnedRb[0] = '\0';
  nvs_close(h);
  if (pinnedRb[0]) ESP_LOGI(TAG, "RaceBox pinned: %s", pinnedRb);
}

// Remembers a RaceBox that was just heard; true if this one may be connected to.
static bool noteRacebox(const char* name, int8_t rssi) {
  const int64_t now = esp_timer_get_time();
  xSemaphoreTake(rbLock, portMAX_DELAY);
  int slot = 0;
  for (int i = 0; i < kMaxSeenRb; i++) {
    if (strcmp(seenRb[i].name, name) == 0) {
      slot = i;
      break;
    }
    if (seenRb[i].atUs < seenRb[slot].atUs) slot = i;  // else the oldest (or an empty one)
  }
  strlcpy(seenRb[slot].name, name, sizeof(seenRb[slot].name));
  seenRb[slot].rssi = rssi;
  seenRb[slot].atUs = now;
  const bool wanted = !pinnedRb[0] || strcmp(pinnedRb, name) == 0;
  xSemaphoreGive(rbLock);
  return wanted && now >= rbLookUntilUs;
}

static void startScan() {
  bleState = BleState::Scanning;
  ble_gap_disc_params params = {};
  params.passive = 0;  // active: the name may only be in the scan response
  params.filter_duplicates = 0;
  params.itvl = BLE_GAP_SCAN_ITVL_MS(100);
  params.window = BLE_GAP_SCAN_WIN_MS(50);
  const int rc = ble_gap_disc(ownAddrType, BLE_HS_FOREVER, &params, onGapEvent, nullptr);
  if (rc == 0) {
    ESP_LOGI(TAG, "BLE scanning for RaceBox...");
  } else if (rc != BLE_HS_EALREADY) {
    ESP_LOGE(TAG, "ble_gap_disc failed: %d", rc);
  }
}

static void disconnect() { ble_gap_terminate(connHandle, BLE_ERR_REM_USER_CONN_TERM); }

static int onSubscribed(uint16_t conn, const ble_gatt_error* err, ble_gatt_attr*, void*) {
  if (err->status != 0) {
    ESP_LOGE(TAG, "Subscribe failed: %d", err->status);
    disconnect();
    return 0;
  }
  connGeneration++;
  bleState = BleState::Connected;
  ble_gap_conn_desc desc;
  if (ble_gap_conn_find(conn, &desc) == 0) {
    ESP_LOGI(TAG, "Subscribed, MTU=%u, interval=%.2f ms, latency=%u, timeout=%u ms",
             ble_att_mtu(conn), desc.conn_itvl * 1.25, desc.conn_latency,
             desc.supervision_timeout * 10);
  }
  return 0;
}

static int onDescriptor(uint16_t conn, const ble_gatt_error* err, uint16_t, const ble_gatt_dsc* dsc,
                        void*) {
  if (err->status == 0) {
    if (!cccdHandle && dsc->uuid.u.type == BLE_UUID_TYPE_16 &&
        dsc->uuid.u16.value == BLE_GATT_DSC_CLT_CFG_UUID16) {
      cccdHandle = dsc->handle;
    }
    return 0;
  }
  static const uint8_t kEnableNotify[] = {0x01, 0x00};
  if (err->status != BLE_HS_EDONE || !cccdHandle ||
      ble_gattc_write_flat(conn, cccdHandle, kEnableNotify, sizeof(kEnableNotify), onSubscribed,
                           nullptr) != 0) {
    ESP_LOGE(TAG, "TX CCCD not found");
    disconnect();
  }
  return 0;
}

static int onCharacteristic(uint16_t conn, const ble_gatt_error* err, const ble_gatt_chr* chr,
                            void*) {
  if (err->status == 0) {
    txValHandle = chr->val_handle;
    return 0;
  }
  if (err->status != BLE_HS_EDONE || !txValHandle ||
      ble_gattc_disc_all_dscs(conn, txValHandle, svcEnd, onDescriptor, nullptr) != 0) {
    ESP_LOGE(TAG, "UART TX characteristic not found");
    disconnect();
  }
  return 0;
}

static int onService(uint16_t conn, const ble_gatt_error* err, const ble_gatt_svc* svc, void*) {
  if (err->status == 0) {
    svcStart = svc->start_handle;
    svcEnd = svc->end_handle;
    return 0;
  }
  if (err->status != BLE_HS_EDONE || !svcStart ||
      ble_gattc_disc_chrs_by_uuid(conn, svcStart, svcEnd, &kUartTx.u, onCharacteristic,
                                  nullptr) != 0) {
    ESP_LOGE(TAG, "UART service not found");
    disconnect();
  }
  return 0;
}

// GATT procedures are run one after another: MTU, service, characteristic,
// descriptor, then the CCCD write that starts the notifications.
static void discoverService(uint16_t conn) {
  const int rc = ble_gattc_disc_svc_by_uuid(conn, &kUartService.u, onService, nullptr);
  if (rc != 0) {
    ESP_LOGE(TAG, "Service discovery failed to start: %d", rc);
    disconnect();
  }
}

static int onMtu(uint16_t conn, const ble_gatt_error* err, uint16_t, void*) {
  if (err->status != 0) ESP_LOGW(TAG, "MTU exchange failed: %d", err->status);
  discoverService(conn);
  return 0;
}

static void onDiscovery(const ble_gap_disc_desc& disc) {
  if (bleState != BleState::Scanning) return;
  ble_hs_adv_fields fields;
  if (ble_hs_adv_parse_fields(&fields, disc.data, disc.length_data) != 0 ||
      !fields.name_len) {
    return;
  }
  char name[sizeof(targetName)];
  const size_t len = fields.name_len < sizeof(name) - 1 ? fields.name_len : sizeof(name) - 1;
  memcpy(name, fields.name, len);
  name[len] = '\0';
  const std::string_view sv(name);
  if (!sv.starts_with("RaceBox ") || sv.find(CONFIG_DONGLE_RACEBOX_NAME_FILTER) == sv.npos) return;
  if (!noteRacebox(name, disc.rssi)) return;

  bleState = BleState::Connecting;
  ble_gap_disc_cancel();
  memcpy(targetName, name, sizeof(name));
  ESP_LOGI(TAG, "Connecting to %s", targetName);

  ble_gap_conn_params params = {};
  params.scan_itvl = BLE_GAP_SCAN_ITVL_MS(16);
  params.scan_window = BLE_GAP_SCAN_WIN_MS(16);
  params.itvl_min = kConnItvlMin;
  params.itvl_max = kConnItvlMax;
  params.latency = 0;
  params.supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(4000);
  const int rc = ble_gap_connect(ownAddrType, &disc.addr, 5000, &params, onGapEvent, nullptr);
  if (rc != 0) {
    ESP_LOGE(TAG, "ble_gap_connect failed: %d", rc);
    startScan();
  }
}

static void pushNotification(os_mbuf* om) {
  uint8_t buf[256];
  const uint16_t total = OS_MBUF_PKTLEN(om);
  for (uint16_t off = 0; off < total;) {
    const uint16_t n = total - off < sizeof(buf) ? total - off : sizeof(buf);
    os_mbuf_copydata(om, off, n, buf);
    const size_t sent = xStreamBufferSend(rxStream, buf, n, 0);
    if (sent < n) droppedBytes += n - sent;
    off += n;
  }
}

static int onGapEvent(ble_gap_event* ev, void*) {
  switch (ev->type) {
    case BLE_GAP_EVENT_DISC:
      onDiscovery(ev->disc);
      break;
    case BLE_GAP_EVENT_DISC_COMPLETE:
      if (bleState == BleState::Scanning) startScan();
      break;
    case BLE_GAP_EVENT_CONNECT:
      if (ev->connect.status != 0) {
        ESP_LOGW(TAG, "Connect failed: %d", ev->connect.status);
        startScan();
        break;
      }
      connHandle = ev->connect.conn_handle;
      peerItvlMin = kConnItvlMin;
      svcStart = svcEnd = txValHandle = cccdHandle = 0;
      // The peer may have exchanged the MTU already; go on without it then.
      if (ble_gattc_exchange_mtu(connHandle, onMtu, nullptr) != 0) discoverService(connHandle);
      break;
    case BLE_GAP_EVENT_DISCONNECT:
      ESP_LOGW(TAG, "BLE disconnected, reason=0x%x", ev->disconnect.reason);
      connHandle = BLE_HS_CONN_HANDLE_NONE;
      startScan();
      break;
    case BLE_GAP_EVENT_L2CAP_UPDATE_REQ: {
      // This path can only accept the peer's values as they are or reject them,
      // so accept and narrow the interval afterwards (BLE_GAP_EVENT_CONN_UPDATE).
      const ble_gap_upd_params* peer = ev->conn_update_req.peer_params;
      peerItvlMin = peer->itvl_min > kConnItvlMin ? peer->itvl_min : kConnItvlMin;
      ESP_LOGI(TAG, "RaceBox asked for interval %.2f-%.2f ms", peer->itvl_min * 1.25,
               peer->itvl_max * 1.25);
      break;
    }
    case BLE_GAP_EVENT_CONN_UPDATE_REQ: {
      // Link-layer request: pick the shortest interval within its range.
      ble_gap_upd_params* self = ev->conn_update_req.self_params;
      peerItvlMin = self->itvl_min > kConnItvlMin ? self->itvl_min : kConnItvlMin;
      ESP_LOGI(TAG, "RaceBox asked for interval %.2f-%.2f ms", self->itvl_min * 1.25,
               self->itvl_max * 1.25);
      self->itvl_min = self->itvl_max = peerItvlMin;
      self->latency = 0;
      break;
    }
    case BLE_GAP_EVENT_CONN_UPDATE: {
      ble_gap_conn_desc desc;
      if (ble_gap_conn_find(ev->conn_update.conn_handle, &desc) != 0) break;
      ESP_LOGI(TAG, "Connection updated: status=%d interval=%.2f ms latency=%u",
               ev->conn_update.status, desc.conn_itvl * 1.25, desc.conn_latency);
      if (ev->conn_update.status == 0 && desc.conn_itvl > peerItvlMin) {
        ble_gap_upd_params params = {};
        params.itvl_min = params.itvl_max = peerItvlMin;
        params.latency = 0;
        params.supervision_timeout = desc.supervision_timeout;
        const int rc = ble_gap_update_params(ev->conn_update.conn_handle, &params);
        if (rc != 0) ESP_LOGW(TAG, "ble_gap_update_params failed: %d", rc);
      }
      break;
    }
    case BLE_GAP_EVENT_NOTIFY_RX:
      if (ev->notify_rx.attr_handle == txValHandle) pushNotification(ev->notify_rx.om);
      break;
    default:
      break;
  }
  return 0;
}

// ---------------------------------------------------------------------------
// BLE peripheral: the service the phone page (web/index.html, Web Bluetooth) and tools/ble-config.py
// talk to. Always advertised; one client at a time. Like m5camera-ble-wifi it is not encrypted or
// paired (pairing without stored bonds asks the phone again on every connection, and browsers
// handle that poorly), so anyone within BLE range can read the values and set the Wi-Fi network.
//   status  (read):   JSON, see statusJson()
//   wifi    (write):  "<ssid>\t<password>", saved to NVS and applied at once
//   live    (notify): what goes out over UDP, thinned out, plus the console's answers. Each
//                     notification is [kind][index | 0x80 on the last chunk][bytes]; kind is
//                     'o' obd, 'r' racebox, 's' status (JSON) or 'l' (one line of console output)
//   command (write):  one console command line (see handleCommand), answered on `live` as 'l'

// 9b3c0001-4e5f-4a2b-8c6d-2f1e0a7b5c3d and ...0002 - ...0005
static constexpr ble_uuid128_t kConfigService = uuid128(
    {0x9B, 0x3C, 0x00, 0x01, 0x4E, 0x5F, 0x4A, 0x2B, 0x8C, 0x6D, 0x2F, 0x1E, 0x0A, 0x7B, 0x5C, 0x3D});
static constexpr ble_uuid128_t kConfigStatus = uuid128(
    {0x9B, 0x3C, 0x00, 0x02, 0x4E, 0x5F, 0x4A, 0x2B, 0x8C, 0x6D, 0x2F, 0x1E, 0x0A, 0x7B, 0x5C, 0x3D});
static constexpr ble_uuid128_t kConfigWifi = uuid128(
    {0x9B, 0x3C, 0x00, 0x03, 0x4E, 0x5F, 0x4A, 0x2B, 0x8C, 0x6D, 0x2F, 0x1E, 0x0A, 0x7B, 0x5C, 0x3D});

static constexpr ble_uuid128_t kConfigLive = uuid128(
    {0x9B, 0x3C, 0x00, 0x04, 0x4E, 0x5F, 0x4A, 0x2B, 0x8C, 0x6D, 0x2F, 0x1E, 0x0A, 0x7B, 0x5C, 0x3D});
static constexpr ble_uuid128_t kConfigCommand = uuid128(
    {0x9B, 0x3C, 0x00, 0x05, 0x4E, 0x5F, 0x4A, 0x2B, 0x8C, 0x6D, 0x2F, 0x1E, 0x0A, 0x7B, 0x5C, 0x3D});

static std::atomic<uint16_t> configConnHandle{BLE_HS_CONN_HANDLE_NONE};
static uint16_t liveHandle;
static std::atomic<bool> liveSubscribed{false};

static void handleCommand(char* line);

bool app::bleLive(char kind, const char* buf, size_t len) {
  if (!liveSubscribed) return false;
  const uint16_t conn = configConnHandle;
  if (conn == BLE_HS_CONN_HANDLE_NONE) return false;
  // The phone is for watching, not logging: a few a second is enough, and the radio is shared
  // with the RaceBox link and Wi-Fi.
  static int64_t lastObd = 0, lastRacebox = 0;
  const int64_t now = esp_timer_get_time();
  if (kind == 'o') {
    if (now - lastObd < 200000) return false;
    lastObd = now;
  } else if (kind == 'r') {
    if (now - lastRacebox < 500000) return false;
    lastRacebox = now;
  }
  const size_t room = ble_att_mtu(conn) - 3 - 2;  // ATT header, then our two bytes
  uint8_t chunk[2 + 244];
  const size_t per = room < 244 ? room : 244;
  for (size_t off = 0, index = 0; off < len || index == 0; index++) {
    const size_t n = len - off < per ? len - off : per;
    chunk[0] = kind;
    chunk[1] = (index & 0x7F) | (off + n >= len ? 0x80 : 0);
    memcpy(chunk + 2, buf + off, n);
    os_mbuf* om = ble_hs_mbuf_from_flat(chunk, 2 + n);
    // No buffer or a full queue: the rest of this message is dropped (the page discards a message with a gap).
    if (!om || ble_gatts_notify_custom(conn, liveHandle, om) != 0) return false;
    off += n;
  }
  return true;
}

// Console output: to the serial console, and to the phone as one line.
void app::reply(const char* fmt, ...) {
  char line[200];
  va_list args;
  va_start(args, fmt);
  const int n = vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  if (n <= 0) return;
  const size_t len = static_cast<size_t>(n) < sizeof(line) ? n : sizeof(line) - 1;
  printf("%s\n", line);
  bleLive('l', line, len);
}

// {"racebox":"connected","racebox_device":"RaceBox Mini 1254301304","obd":"running",
//  "wifi_ssid":"...","wifi_connected":true,"ip":"192.168.11.38"}
static size_t statusJson(char* buf, size_t size) {
  static const char* const kStates[] = {"scanning", "connecting", "connected"};
  const BleState state = bleState;
  char device[sizeof(targetName) * 6];
  char ssid[sizeof(wifiSsid) * 6];
  racebox::jsonEscape(state == BleState::Scanning ? "" : targetName, device, sizeof(device));
  racebox::jsonEscape(wifiSsid, ssid, sizeof(ssid));
  char pin[sizeof(pinnedRb) * 6];
  xSemaphoreTake(rbLock, portMAX_DELAY);
  racebox::jsonEscape(pinnedRb, pin, sizeof(pin));
  xSemaphoreGive(rbLock);
  const bool connected = broadcastAddr != 0;
  char ip[24] = "null";
  esp_netif_ip_info_t info = {};
  if (connected &&
      esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"), &info) == ESP_OK) {
    snprintf(ip, sizeof(ip), "\"" IPSTR "\"", IP2STR(&info.ip));
  }
  const int n = snprintf(buf, size,
                         "{\"racebox\":\"%s\",\"racebox_device\":\"%s\",\"racebox_pin\":\"%s\",\"obd\":\"%s\","
                         "\"wifi_ssid\":\"%s\",\"wifi_connected\":%s,\"ip\":%s}",
                         kStates[static_cast<int>(state)], device, pin, app::obdStateName(app::obdStatus().state), ssid,
                         connected ? "true" : "false", ip);
  return n > 0 && static_cast<size_t>(n) < size ? n : 0;
}

static int onConfigAccess(uint16_t, uint16_t, ble_gatt_access_ctxt* ctxt, void*) {
  if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR && ble_uuid_cmp(ctxt->chr->uuid, &kConfigCommand.u) == 0) {
    char line[200];
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, line, sizeof(line) - 1, &len) != 0) {
      return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    while (len && (line[len - 1] == '\n' || line[len - 1] == '\r')) len--;
    line[len] = '\0';
    handleCommand(line);
    return 0;
  }
  if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
    char json[400];
    const size_t n = statusJson(json, sizeof(json));
    return n && os_mbuf_append(ctxt->om, json, n) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
  }
  if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
    char buf[32 + 1 + 64 + 1];
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf) - 1, &len) != 0) {
      return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    buf[len] = '\0';
    char* tab = strchr(buf, '\t');
    if (!tab) return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
    *tab = '\0';
    if (const char* err = saveWifiCredentials(buf, tab + 1)) {
      ESP_LOGW(TAG, "Wi-Fi write over BLE rejected: %s", err);
      return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
    }
    ESP_LOGI(TAG, "Wi-Fi credentials updated over BLE");
    applyWifiConfig(buf);
    return 0;
  }
  return BLE_ATT_ERR_UNLIKELY;
}

static const ble_gatt_chr_def kConfigChrs[] = {
    {.uuid = &kConfigStatus.u, .access_cb = onConfigAccess, .flags = BLE_GATT_CHR_F_READ},
    {.uuid = &kConfigWifi.u, .access_cb = onConfigAccess, .flags = BLE_GATT_CHR_F_WRITE},
    {.uuid = &kConfigLive.u,
     .access_cb = onConfigAccess,
     .flags = BLE_GATT_CHR_F_NOTIFY,
     .val_handle = &liveHandle},
    {.uuid = &kConfigCommand.u, .access_cb = onConfigAccess, .flags = BLE_GATT_CHR_F_WRITE},
    {},
};

static const ble_gatt_svc_def kConfigSvcs[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &kConfigService.u, .characteristics = kConfigChrs},
    {},
};

static int onConfigGapEvent(ble_gap_event* ev, void*);

static void startConfigAdvertising() {
  if (configConnHandle != BLE_HS_CONN_HANDLE_NONE || ble_gap_adv_active()) return;
  ble_hs_adv_fields adv = {};
  adv.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  adv.uuids128 = &kConfigService;
  adv.num_uuids128 = 1;
  adv.uuids128_is_complete = 1;
  ble_hs_adv_fields rsp = {};
  const char* name = ble_svc_gap_device_name();
  rsp.name = reinterpret_cast<const uint8_t*>(name);
  rsp.name_len = strlen(name);
  rsp.name_is_complete = 1;
  ble_gap_adv_params params = {};
  params.conn_mode = BLE_GAP_CONN_MODE_UND;
  params.disc_mode = BLE_GAP_DISC_MODE_GEN;
  params.itvl_min = BLE_GAP_ADV_ITVL_MS(200);
  params.itvl_max = BLE_GAP_ADV_ITVL_MS(300);
  int rc = ble_gap_adv_set_fields(&adv);
  if (rc == 0) rc = ble_gap_adv_rsp_set_fields(&rsp);
  if (rc == 0) rc = ble_gap_adv_start(ownAddrType, nullptr, BLE_HS_FOREVER, &params, onConfigGapEvent,
                                      nullptr);
  if (rc != 0) ESP_LOGE(TAG, "Config advertising failed: %d", rc);
}

static int onConfigGapEvent(ble_gap_event* ev, void*) {
  switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
      if (ev->connect.status == 0) {
        configConnHandle = ev->connect.conn_handle;
        ESP_LOGI(TAG, "Config client connected");
      } else {
        startConfigAdvertising();
      }
      break;
    case BLE_GAP_EVENT_DISCONNECT:
      configConnHandle = BLE_HS_CONN_HANDLE_NONE;
      liveSubscribed = false;
      ESP_LOGI(TAG, "Config client disconnected, reason=0x%x", ev->disconnect.reason);
      startConfigAdvertising();
      break;
    case BLE_GAP_EVENT_SUBSCRIBE:
      if (ev->subscribe.attr_handle == liveHandle) liveSubscribed = ev->subscribe.cur_notify;
      break;
    default:
      break;
  }
  return 0;
}

static void onBleSync() {
  ESP_ERROR_CHECK(ble_hs_util_ensure_addr(0));
  ESP_ERROR_CHECK(ble_hs_id_infer_auto(0, &ownAddrType));
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  char name[32];
  snprintf(name, sizeof(name), "Lapcam-Dongle-%02X%02X", mac[4], mac[5]);
  ble_svc_gap_device_name_set(name);
  startScan();
  startConfigAdvertising();
}

static void onBleReset(int reason) { ESP_LOGE(TAG, "NimBLE reset, reason=%d", reason); }

static void bleHostTask(void*) {
  nimble_port_run();
  nimble_port_freertos_deinit();
}

static void initBle() {
  ESP_ERROR_CHECK(nimble_port_init());
  ble_hs_cfg.sync_cb = onBleSync;
  ble_hs_cfg.reset_cb = onBleReset;
  // No pairing of our own; if a phone asks for it anyway: Just Works, nothing stored.
  ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
  ble_hs_cfg.sm_bonding = 0;
  ble_hs_cfg.sm_mitm = 0;
  ble_hs_cfg.sm_sc = 1;
  ble_svc_gap_init();
  ble_svc_gatt_init();
  ESP_ERROR_CHECK(ble_gatts_count_cfg(kConfigSvcs));
  ESP_ERROR_CHECK(ble_gatts_add_svcs(kConfigSvcs));
  nimble_port_freertos_init(bleHostTask);
}

// ---------------------------------------------------------------------------
// Data task: reassemble packets and broadcast them as soon as they arrive.

static racebox::UbxParser parser;
static uint32_t dataPackets = 0;
static uint32_t otherPackets = 0;

static void handlePacket() {
  static uint32_t seq = 0;
  if (parser.msgClass() != racebox::kDataClass || parser.msgId() != racebox::kDataId) {
    otherPackets++;
    return;
  }
  racebox::Data d;
  if (!racebox::decodeData(parser.payload(), parser.payloadLen(), d)) return;
  dataPackets++;
  raceboxDataUs = esp_timer_get_time();

  // toJson() returns 0 rather than produce a datagram over the size cap.
  static char json[racebox::kMaxUdpPayload + 1];
  const racebox::JsonMeta meta{targetName, strncmp(targetName, "RaceBox Micro", 13) == 0, seq++};
  const size_t n = racebox::toJson(d, meta, json, sizeof(json));
  if (!n) return;
  app::sendUdp(CONFIG_DONGLE_RACEBOX_UDP_PORT, json, n);
  app::bleLive('r', json, n);
}

static void sendStatus() {
  static const char* const kStates[] = {"scanning", "connecting", "connected"};
  const BleState state = bleState;
  int rssi = 0;
  wifi_ap_record_t ap;
  if (broadcastAddr && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
  esp_netif_ip_info_t ip = {};
  esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"), &ip);

  // The esp32-racebox members, then the OBD side.
  const app::ObdStatus obd = app::obdStatus();
  char ssid[sizeof(wifiSsid) * 6];
  racebox::jsonEscape(wifiSsid, ssid, sizeof(ssid));
  static char json[racebox::kMaxUdpPayload + 1];
  const int n = snprintf(
      json, sizeof(json),
      "{\"type\":\"status\",\"uptime_ms\":%lu,\"ble\":\"%s\",\"device\":\"%s\","
      "\"data_packets\":%lu,\"other_packets\":%lu,\"checksum_errors\":%lu,"
      "\"length_errors\":%lu,\"dropped_bytes\":%lu,\"udp_errors\":%lu,"
      "\"wifi_configured\":%s,\"wifi_ssid\":\"%s\",\"wifi_rssi\":%d,\"ip\":\"" IPSTR "\",\"free_heap\":%lu,"
      "\"obd\":{\"state\":\"%s\",\"car\":\"%s\",\"ecu\":\"%lX\",\"can_frames\":%lu,\"bus_errors\":%lu,"
      "\"responses\":%lu,\"timeouts\":%lu,\"messages\":%lu,\"batt_mv\":%d}}",
      (unsigned long)(esp_timer_get_time() / 1000), kStates[static_cast<int>(state)],
      state == BleState::Scanning ? "" : targetName, (unsigned long)dataPackets,
      (unsigned long)otherPackets, (unsigned long)parser.checksumErrors(),
      (unsigned long)parser.lengthErrors(), (unsigned long)droppedBytes.load(),
      (unsigned long)udpErrors.load(), wifiConfigured.load() ? "true" : "false", ssid, rssi, IP2STR(&ip.ip),
      (unsigned long)esp_get_free_heap_size(), app::obdStateName(obd.state), obd.car,
      (unsigned long)obd.ecu,
      (unsigned long)obd.canFrames, (unsigned long)obd.busErrors, (unsigned long)obd.responses,
      (unsigned long)obd.timeouts, (unsigned long)obd.messages, obd.battMv);
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(json)) return;
  app::sendUdp(CONFIG_DONGLE_RACEBOX_UDP_PORT, json, n);
  app::bleLive('s', json, n);
  ESP_LOGI(TAG, "%s", json);
}

static void dataTask(void*) {
  uint8_t buf[256];
  uint32_t generation = 0;
  int64_t lastStatus = 0;
  for (;;) {
    // Wakes as soon as any bytes arrive; the timeout only paces the status message.
    const size_t n = xStreamBufferReceive(rxStream, buf, sizeof(buf), pdMS_TO_TICKS(100));
    if (connGeneration != generation) {
      generation = connGeneration;
      parser.reset();
    }
    for (size_t i = 0; i < n; i++) {
      if (parser.feed(buf[i])) handlePacket();
    }
    const int64_t now = esp_timer_get_time();
    if (now - lastStatus >= 1000000) {
      lastStatus = now;
      sendStatus();
    }
  }
}

// ---------------------------------------------------------------------------
// Serial console commands (one per line):
//   wifi-set<TAB><ssid><TAB><password>   remember a network (or change its password) and reconnect
//   wifi-up<TAB><ssid>                   move one network a place up in the priority order
//   wifi-use<TAB><ssid>                  use this saved network now and only it (until wifi-auto or a restart)
//   wifi-auto                            back to choosing by priority (stays on the current network)
//   wifi-del<TAB><ssid>                  forget one network
//   wifi-clear                           forget all networks
//   wifi-list                            saved networks in priority order, one "WIFI<TAB>ssid<TAB>open|secured" line each
//   ble-disconnect                       drop the BLE link (it reconnects by itself)
//   rb-list                              the RaceBoxes heard lately: "RB<TAB>name<TAB>rssi<TAB>flags" lines
//   rb-use<TAB><name>                    connect to this RaceBox only (kept in NVS)
//   rb-auto                              any RaceBox will do again (stays on the current one)
//   rb-scan                              drop the RaceBox link and listen for 4 s, to fill rb-list
//   car-list                             car profiles in this firmware
//   car-set <name>                       use a car profile: only listen to the car's own frames
//   car-clear                            no profile: OBD-II polling
//   fuel-reset                           start the fuel used / distance totals from zero
//   cam-image <ip> <vflip|hflip>=<true|false|toggle>   flip the picture of a lapcam camera
//   cam-pass<TAB><password> / cam-pass-clear          the cameras' sign-in password (NVS)
//   cam-shot <ip>                                      a small still picture, to the phone
//   cam-state <ip>                                     the camera's recording / streaming state, to the phone
//   cam-set <ip> <rec|rec-auto|live|live-auto>=<on|off>   SD recording / YouTube streaming: now, or when the camera boots
//   can-survey                           list the CAN ids on the bus (listens for 3 s)

// Leaves the RaceBox that is connected (or being connected to); scanning starts again by itself.
static void leaveRacebox() {
  const BleState state = bleState;
  if (state == BleState::Connected) disconnect();
  if (state == BleState::Connecting) ble_gap_conn_cancel();
}

// "" removes the pin. Returns an error message, or nullptr.
static const char* pinRacebox(const char* name) {
  if (name[0] && strncmp(name, "RaceBox ", 8) != 0) return "not a RaceBox name";
  if (strlen(name) >= sizeof(pinnedRb)) return "name too long";
  nvs_handle_t h;
  if (nvs_open("rb", NVS_READWRITE, &h) != ESP_OK) return "nvs open failed";
  esp_err_t err = name[0] ? nvs_set_str(h, "name", name) : nvs_erase_key(h, "name");
  if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
  if (err == ESP_OK) err = nvs_commit(h);
  nvs_close(h);
  if (err != ESP_OK) return "nvs write failed";
  xSemaphoreTake(rbLock, portMAX_DELAY);
  strlcpy(pinnedRb, name, sizeof(pinnedRb));
  xSemaphoreGive(rbLock);
  if (name[0] && bleState != BleState::Scanning && strcmp(targetName, name) != 0) leaveRacebox();
  return nullptr;
}

// One "RB\t<name>\t<rssi or ->\t<flags>" line per RaceBox: those heard in the last minute, the one
// connected and the pinned one. Flags: "connected", "pinned", joined with a comma.
static void listRaceboxes() {
  const int64_t now = esp_timer_get_time();
  SeenRacebox copy[kMaxSeenRb + 2] = {};
  char pinned[sizeof(pinnedRb)];
  xSemaphoreTake(rbLock, portMAX_DELAY);
  memcpy(copy, seenRb, sizeof(seenRb));
  strlcpy(pinned, pinnedRb, sizeof(pinned));
  xSemaphoreGive(rbLock);
  char current[sizeof(SeenRacebox::name)] = "";
  if (bleState == BleState::Connected) strlcpy(current, targetName, sizeof(current));
  int n = kMaxSeenRb;
  for (const char* extra : {current, pinned}) {
    bool have = !extra[0];
    for (int i = 0; i < n && !have; i++) have = strcmp(copy[i].name, extra) == 0;
    if (!have) strlcpy(copy[n++].name, extra, sizeof(copy[0].name));
  }
  for (int i = 0; i < n; i++) {
    const SeenRacebox& r = copy[i];
    if (!r.name[0]) continue;
    const bool isCurrent = current[0] && strcmp(r.name, current) == 0;
    const bool isPinned = pinned[0] && strcmp(r.name, pinned) == 0;
    const bool heard = r.atUs != 0 && now - r.atUs < kSeenRbKeepUs;
    if (!heard && !isCurrent && !isPinned) continue;
    char rssi[8] = "-";
    if (heard) snprintf(rssi, sizeof(rssi), "%d", r.rssi);
    app::reply("RB\t%s\t%s\t%s%s%s", r.name, rssi, isCurrent ? "connected" : "",
               isCurrent && isPinned ? "," : "", isPinned ? "pinned" : "");
  }
}

static void handleCommand(char* line) {
  if (strcmp(line, "rb-list") == 0) {
    listRaceboxes();
    app::reply("OK rb-list");
  } else if (strncmp(line, "rb-use\t", 7) == 0 || strcmp(line, "rb-auto") == 0) {
    const bool use = line[3] == 'u';
    if (const char* err = !use ? pinRacebox("") : line[7] ? pinRacebox(line + 7) : "usage: rb-use<TAB>name") {
      app::reply("ERR %s", err);
    } else {
      app::reply(use ? "OK racebox pinned" : "OK racebox auto");
    }
  } else if (strcmp(line, "rb-scan") == 0) {
    rbLookUntilUs = esp_timer_get_time() + kRbLookUs;
    leaveRacebox();
    app::reply("OK looking for RaceBoxes");
  } else if (strncmp(line, "wifi-set\t", 9) == 0) {
    char* ssid = line + 9;
    char* tab = strchr(ssid, '\t');
    if (!tab || tab == ssid) {
      app::reply("ERR usage: wifi-set<TAB>ssid<TAB>password");
      return;
    }
    *tab = '\0';
    if (const char* err = saveWifiCredentials(ssid, tab + 1)) {
      app::reply("ERR %s", err);
      return;
    }
    app::reply("OK wifi saved");
    applyWifiConfig(ssid);
  } else if (strncmp(line, "wifi-up\t", 8) == 0) {
    // The link is kept: the new order counts from the next time it has to connect.
    if (const char* err = raiseWifiNetwork(line + 8)) {
      app::reply("ERR %s", err);
      return;
    }
    app::reply("OK wifi raised");
  } else if (strncmp(line, "wifi-use\t", 9) == 0) {
    if (const char* err = pinWifiNetwork(line + 9)) {
      app::reply("ERR %s", err);
      return;
    }
    app::reply("OK wifi use");
    if (strcmp(wifiSsid, line + 9) != 0 || broadcastAddr == 0) applyWifiConfig(nullptr);  // leave the current one
  } else if (strcmp(line, "wifi-auto") == 0) {
    pinWifiNetwork(nullptr);
    app::reply("OK wifi auto");
  } else if (strncmp(line, "wifi-del\t", 9) == 0) {
    if (const char* err = deleteWifiNetwork(line + 9)) {
      app::reply("ERR %s", err);
      return;
    }
    app::reply("OK wifi deleted");
    applyWifiConfig(line + 9);
  } else if (strcmp(line, "wifi-list") == 0) {
    listWifiNetworks();
    app::reply("OK wifi-list");
  } else if (strcmp(line, "wifi-clear") == 0) {
    deleteWifiNetwork(nullptr);
    app::reply("OK wifi cleared");
    applyWifiConfig(nullptr);
  } else if (strcmp(line, "ble-disconnect") == 0) {
    if (bleState == BleState::Connected) {
      disconnect();
      app::reply("OK ble disconnecting");
    } else {
      app::reply("ERR ble not connected");
    }
  } else if (strcmp(line, "car-list") == 0) {
    app::carList();
    app::reply("OK");
  } else if (strncmp(line, "car-set ", 8) == 0 || strcmp(line, "car-clear") == 0) {
    const char* name = line[4] == 's' ? line + 8 : "";
    if (const char* err = line[4] == 's' && !name[0] ? "usage: car-set <name>" : app::carSet(name)) {
      app::reply("ERR %s", err);
    } else {
      app::reply("OK car %s", name[0] ? name : "(none)");
    }
  } else if (strncmp(line, "cam-image ", 10) == 0) {
    if (const char* err = app::camImage(line + 10)) {
      app::reply("ERR %s", err);
    } else {
      app::reply("OK sent to the camera");
    }
  } else if (strncmp(line, "cam-pass\t", 9) == 0 || strcmp(line, "cam-pass-clear") == 0) {
    const bool clear = line[8] == '-';
    if (const char* err = app::camPassword(clear ? "" : line + 9)) {
      app::reply("ERR %s", err);
    } else {
      app::reply(clear ? "OK camera password cleared" : "OK camera password saved");
    }
  } else if (strncmp(line, "cam-shot ", 9) == 0) {
    if (const char* err = app::camShot(line + 9)) app::reply("ERR %s", err);
  } else if (strncmp(line, "cam-state ", 10) == 0) {
    if (const char* err = app::camState(line + 10)) app::reply("ERR cam-ctl: %s", err);
  } else if (strncmp(line, "cam-set ", 8) == 0) {
    if (const char* err = app::camSet(line + 8)) app::reply("ERR cam-ctl: %s", err);
  } else if (strcmp(line, "fuel-reset") == 0) {
    app::fuelReset();
    app::reply("OK fuel reset");
  } else if (strcmp(line, "can-survey") == 0) {
    app::canSurvey();
    app::reply("OK survey started");
  } else if (line[0]) {
    app::reply("ERR unknown command");
  }
}

static void consoleTask(void*) {
  char line[200];
  size_t len = 0;
  for (;;) {
    uint8_t c;
    if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) <= 0) continue;
    if (c == '\r') continue;
    if (c == '\n') {
      line[len] = '\0';
      handleCommand(line);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = static_cast<char>(c);
    }
  }
}

static void initConsole() {
  usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
  usb_serial_jtag_vfs_use_driver();
}

// ---------------------------------------------------------------------------
// LEDs (WiCAN OBD: power is active high, the other two active low). What they say:
//   PWR        blinking: powered            steady: the car's values are being read (CAN works)
//   CONNECTED  off: no Wi-Fi   blinking: on a Wi-Fi network   steady: a lapcam camera is there too
//   ACTIVE     steady: data is coming from the RaceBox

static constexpr gpio_num_t kLedPower = GPIO_NUM_7;
static constexpr gpio_num_t kLedConnected = GPIO_NUM_8;
static constexpr gpio_num_t kLedActive = GPIO_NUM_9;
// A camera sends a beacon every 5 s; a few may be lost. RaceBox data comes 25 times a second.
static constexpr int64_t kLapcamGoneUs = 20 * 1000000LL;
static constexpr int64_t kRaceboxGoneUs = 1000000LL;

static void updateLeds(void*) {
  static uint32_t tick = 0;
  const bool blink = (tick++ / 5) % 2 == 0;  // 100 ms ticks: half a second on, half off
  const int64_t now = esp_timer_get_time();
  const bool can = app::obdStatus().state == app::ObdState::Running;
  const bool wifi = broadcastAddr != 0;
  const int64_t cam = app::lapcamSeenUs(), rb = raceboxDataUs;
  const bool lapcam = wifi && cam != 0 && now - cam < kLapcamGoneUs;
  const bool racebox = rb != 0 && now - rb < kRaceboxGoneUs;
  gpio_set_level(kLedPower, can || blink ? 1 : 0);
  gpio_set_level(kLedConnected, lapcam || (wifi && blink) ? 0 : 1);
  gpio_set_level(kLedActive, racebox ? 0 : 1);
}

static void initLeds() {
  for (const gpio_num_t pin : {kLedPower, kLedConnected, kLedActive}) {
    gpio_reset_pin(pin);
    gpio_set_level(pin, pin == kLedPower ? 0 : 1);  // all off before the pin drives
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  }
  gpio_set_level(kLedPower, 1);
  static esp_timer_handle_t timer;
  const esp_timer_create_args_t args = {.callback = updateLeds, .name = "leds"};
  ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 100000));
}

// ---------------------------------------------------------------------------

extern "C" void app_main() {
  netsLock = xSemaphoreCreateMutex();
  rbLock = xSemaphoreCreateMutex();
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
  loadRaceboxPin();

  esp_pm_config_t pm = {};
  pm.max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
  pm.min_freq_mhz = CONFIG_DONGLE_CPU_MIN_MHZ;
  pm.light_sleep_enable = false;
  ESP_ERROR_CHECK(esp_pm_configure(&pm));

  initLeds();
  initConsole();
  rxStream = xStreamBufferCreate(8192, 1);
  initWifi();
  initBle();
  app::obdStart();
  app::lapcamStart();

  xTaskCreate(dataTask, "data", 6144, nullptr, 10, nullptr);
  xTaskCreate(consoleTask, "console", 4096, nullptr, 2, nullptr);
}
