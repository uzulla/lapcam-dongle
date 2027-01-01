// The car side, over the WiCAN OBD's CAN transceiver. Two ways to get values, chosen by `car-set`:
//  - With a car profile (components/obd/signals.h): listen to the frames the car broadcasts by
//    itself and decode them. Nothing is transmitted, unless the profile has values that must be
//    asked for; those requests start only once the car's own frames are being received (so the
//    bus is awake and the bitrate is right).
//  - Without one: OBD-II polling. Frames move between the TWAI controller and obd::Engine, which
//    decides what to ask and reads the answers.
// Either way the result goes out as JSON datagrams on the OBD port.
//
// When polling, the dongle is a guest on the car's bus:
//  - It first listens without transmitting (not even acknowledgements). If the bus is busy at
//    another bitrate it stays silent; sending there would disturb the car's own traffic.
//  - It only ever sends service 01 requests (read current data), one at a time.
//  - While no ECU answers (ignition off) it asks less and less often.

#include <string.h>

#include <atomic>

#include "app.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "obd.h"
#include "sdkconfig.h"
#include "signals.h"

static const char* TAG = "obd";

// WiCAN OBD (hardware v3.00), from MeatPi's wican-fw hw_config.h / sleep_mode.c.
static constexpr gpio_num_t kCanTx = GPIO_NUM_0;
static constexpr gpio_num_t kCanRx = GPIO_NUM_3;
static constexpr gpio_num_t kCanStandby = GPIO_NUM_6;       // low = transceiver active
static constexpr adc_channel_t kBattChannel = ADC_CHANNEL_4;  // GPIO4, behind a 100k / 16k divider
static constexpr int kBattMul = 116, kBattDiv = 16;

static constexpr uint32_t kListenMs = 300;
// With a profile: one datagram every 40 ms (25 a second, like the RaceBox).
static constexpr uint32_t kProfileSendMs = 40;
static constexpr uint32_t kSurveyMs = 3000;
static constexpr uint32_t kRetryMinMs = 1000, kRetryMaxMs = 8000;

// ---------------------------------------------------------------------------
// Status shared with main.cpp

static std::atomic<app::ObdState> state{app::ObdState::Listening};
static std::atomic<uint32_t> ecuId{0};
static std::atomic<uint32_t> canFrames{0}, busErrors{0}, rxOverflow{0};
static std::atomic<uint32_t> responses{0}, timeouts{0}, messages{0};
static std::atomic<int> battMv{-1};

// The car profile in use, nullptr = OBD-II polling. Read by the interrupt as well.
static std::atomic<const obd::Profile*> profile{nullptr};
// Bumped when the profile changes or a survey is asked for: whatever the task is doing, it returns to its main loop.
static std::atomic<uint32_t> interrupts{0};
// Fuel used and distance since power-on or `fuel-reset`. Outlives a change of mode or a bus restart.
static obd::FuelMeter fuelMeter;
static std::atomic<bool> fuelResetAsked{false};
static std::atomic<bool> surveyRequested{false};

app::ObdStatus app::obdStatus() {
  const obd::Profile* p = profile;
  return {state, ecuId, canFrames, busErrors, responses, timeouts, messages, battMv, p ? p->name : ""};
}

const char* app::obdStateName(ObdState s) {
  static const char* const kNames[] = {"listening", "wrong_bitrate", "no_answer", "running"};
  return kNames[static_cast<int>(s)];
}

static void setState(app::ObdState s) {
  if (state.exchange(s) != s) ESP_LOGI(TAG, "%s", app::obdStateName(s));
}

static uint32_t nowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------------------
// Supply voltage

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t adcCali;

static void initBatt() {
  adc_oneshot_unit_init_cfg_t unit = {};
  unit.unit_id = ADC_UNIT_1;
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &adc));
  adc_oneshot_chan_cfg_t chan = {};
  chan.atten = ADC_ATTEN_DB_12;
  chan.bitwidth = ADC_BITWIDTH_DEFAULT;
  ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, kBattChannel, &chan));
  adc_cali_curve_fitting_config_t cali = {};
  cali.unit_id = ADC_UNIT_1;
  cali.chan = kBattChannel;
  cali.atten = ADC_ATTEN_DB_12;
  cali.bitwidth = ADC_BITWIDTH_DEFAULT;
  if (adc_cali_create_scheme_curve_fitting(&cali, &adcCali) != ESP_OK) {
    ESP_LOGW(TAG, "ADC calibration not available; supply voltage is not reported");
    adcCali = nullptr;
  }
}

// At most once a second: average of 8 samples.
static void readBatt() {
  static int64_t lastUs = -1000000;
  const int64_t now = esp_timer_get_time();
  if (!adcCali || now - lastUs < 1000000) return;
  lastUs = now;
  int sum = 0, n = 0;
  for (int i = 0; i < 8; i++) {
    int raw, mv;
    if (adc_oneshot_read(adc, kBattChannel, &raw) == ESP_OK &&
        adc_cali_raw_to_voltage(adcCali, raw, &mv) == ESP_OK) {
      sum += mv;
      n++;
    }
  }
  if (n) battMv = sum / n * kBattMul / kBattDiv;
}

// ---------------------------------------------------------------------------
// TWAI. The callbacks run in the interrupt; they only hand events to the task.

enum class EvType : uint8_t { Rx, TxDone, TxFailed, BusOff };
struct Event {
  EvType type;
  obd::CanFrame frame;
};
static QueueHandle_t events;

// Survey: every id seen while listening, with how often and its latest bytes.
struct SurveyEntry {
  uint32_t id;
  bool ext;
  uint8_t len;
  uint8_t data[8];
  uint32_t count;
};
static constexpr size_t kSurveyMax = 96;
static SurveyEntry survey[kSurveyMax];
static size_t surveyCount;
static uint32_t surveyDropped;
static std::atomic<bool> surveying{false};

static void surveyAdd(uint32_t id, bool ext, const uint8_t* data, uint8_t len) {
  size_t i = 0;
  while (i < surveyCount && (survey[i].id != id || survey[i].ext != ext)) i++;
  if (i == surveyCount) {
    if (surveyCount == kSurveyMax) {
      surveyDropped++;
      return;
    }
    survey[surveyCount++] = {id, ext, 0, {}, 0};
  }
  survey[i].len = len;
  memcpy(survey[i].data, data, len);
  survey[i].count++;
}

static bool post(const Event& ev) {
  BaseType_t woken = pdFALSE;
  if (xQueueSendFromISR(events, &ev, &woken) != pdTRUE) rxOverflow++;
  return woken == pdTRUE;
}

static bool onRxDone(twai_node_handle_t node, const twai_rx_done_event_data_t*, void*) {
  uint8_t data[8];
  twai_frame_t f = {};
  f.buffer = data;
  f.buffer_len = sizeof(data);
  if (twai_node_receive_from_isr(node, &f) != ESP_OK) return false;
  canFrames++;
  const uint32_t id = f.header.id;
  const uint8_t len = f.header.dlc < 8 ? f.header.dlc : 8;
  if (f.header.rtr) return false;
  if (surveying) {
    surveyAdd(id, f.header.ide, data, len);
    return false;
  }
  // On many cars the OBD port carries all of the powertrain traffic (a thousand frames a second
  // and more). Only what is used goes on to the task: the profile's frames, or answers from ECUs
  // (11-bit 7E8-7EF, 29-bit 18DAF1xx).
  if (const obd::Profile* p = profile) {
    if (f.header.ide || !obd::profileWants(*p, id)) return false;
  } else if (f.header.ide ? (id & 0x1FFFFF00) != 0x18DAF100 : (id & 0x7F8) != 0x7E8) {
    return false;
  }
  Event ev = {};
  ev.type = EvType::Rx;
  ev.frame.id = id;
  ev.frame.ext = f.header.ide;
  ev.frame.len = len;
  memcpy(ev.frame.data, data, len);
  return post(ev);
}

static bool onTxDone(twai_node_handle_t, const twai_tx_done_event_data_t* e, void*) {
  Event ev = {};
  ev.type = e->is_tx_success ? EvType::TxDone : EvType::TxFailed;
  return post(ev);
}

static bool onStateChange(twai_node_handle_t, const twai_state_change_event_data_t* e, void*) {
  if (e->new_sta != TWAI_ERROR_BUS_OFF) return false;
  Event ev = {};
  ev.type = EvType::BusOff;
  return post(ev);
}

static bool onError(twai_node_handle_t, const twai_error_event_data_t*, void*) {
  busErrors++;
  return false;
}

static twai_node_handle_t openNode(uint32_t bitrate, bool listenOnly) {
  twai_onchip_node_config_t cfg = {};
  cfg.io_cfg.tx = kCanTx;
  cfg.io_cfg.rx = kCanRx;
  cfg.io_cfg.quanta_clk_out = GPIO_NUM_NC;
  cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
  cfg.bit_timing.bitrate = bitrate;
  // A request that is not acknowledged is tried twice more, then reported as failed.
  cfg.fail_retry_cnt = 2;
  cfg.tx_queue_depth = 2;
  cfg.flags.enable_listen_only = listenOnly;
  twai_node_handle_t node = nullptr;
  ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &node));
  twai_event_callbacks_t cbs = {};
  cbs.on_tx_done = onTxDone;
  cbs.on_rx_done = onRxDone;
  cbs.on_state_change = onStateChange;
  cbs.on_error = onError;
  ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &cbs, nullptr));
  xQueueReset(events);
  ESP_ERROR_CHECK(twai_node_enable(node));
  return node;
}

static void closeNode(twai_node_handle_t node) {
  twai_node_disable(node);
  twai_node_delete(node);
}

// ---------------------------------------------------------------------------

enum class Bus { Silent, Alive, WrongBitrate };

// Listens for kListenMs without sending anything.
static Bus listen() {
  const uint32_t frames0 = canFrames, errors0 = busErrors;
  twai_node_handle_t node = openNode(CONFIG_DONGLE_CAN_BITRATE, true);
  vTaskDelay(pdMS_TO_TICKS(kListenMs));
  closeNode(node);
  if (canFrames != frames0) return Bus::Alive;
  return busErrors != errors0 ? Bus::WrongBitrate : Bus::Silent;
}

static obd::Engine engine;

static uint32_t seq = 0;

// `survey`: listens for kSurveyMs and prints every id seen, to find out what a car broadcasts.
static void runSurvey() {
  const obd::Profile* p = profile;
  const uint32_t bitrate = p ? p->bitrate : CONFIG_DONGLE_CAN_BITRATE;
  const uint32_t frames0 = canFrames, errors0 = busErrors;
  surveyCount = 0;
  surveyDropped = 0;
  surveying = true;
  twai_node_handle_t node = openNode(bitrate, true);
  vTaskDelay(pdMS_TO_TICKS(kSurveyMs));
  closeNode(node);
  surveying = false;
  for (size_t i = 0; i < surveyCount; i++) {
    const SurveyEntry& e = survey[i];
    char hex[3 * 8 + 1] = "";
    for (int k = 0; k < e.len; k++) snprintf(hex + 3 * k, 4, " %02X", e.data[k]);
    app::reply("SURVEY id=%0*lX hz=%.1f len=%d data=%s", e.ext ? 8 : 3, static_cast<unsigned long>(e.id),
               e.count * 1000.0 / kSurveyMs, e.len, hex);
    vTaskDelay(pdMS_TO_TICKS(20));  // let the BLE notifications drain
  }
  app::reply("SURVEY done bitrate=%lu ids=%u more_ids=%lu frames=%lu bus_errors=%lu",
         static_cast<unsigned long>(bitrate), static_cast<unsigned>(surveyCount),
         static_cast<unsigned long>(surveyDropped), static_cast<unsigned long>(canFrames - frames0),
         static_cast<unsigned long>(busErrors - errors0));
}

// With a profile: listens and sends the decoded values every kProfileSendMs; asks for the
// profile's polled values, if it has any. Returns when the profile changes, a survey is asked
// for, or the controller needs a fresh start.
// A profile that is polls only (nothing to listen to) asks from the start, and also returns when
// the ECU has not answered for kAskQuietMs. The result is whether values were read at all.
static bool follow(const obd::Profile& p) {
  static constexpr uint32_t kAskQuietMs = 3000;
  const bool askOnly = p.count == 0;
  bool everAlive = false;
  static uint8_t txData[8];
  static twai_frame_t txFrame;
  const uint32_t mark = interrupts;
  obd::Decoder decoder(p);
  // Starts unable to transmit (not even acknowledgements or error frames). A profile with polls
  // switches to a transmitting controller once the car's frames are being received, and back
  // when they stop.
  twai_node_handle_t node = openNode(p.bitrate, !askOnly);
  bool canSend = askOnly;
  uint32_t freshAt = nowMs();
  uint32_t sentAt = nowMs();
  uint32_t errors0 = busErrors, checkedAt = sentAt;
  bool wrongBitrate = false;
  bool txBusy = false, restart = false;
  uint32_t txAt = 0;
  ESP_LOGI(TAG, "following %s (%s), %s", p.name, p.title,
           askOnly ? "asking for everything" : p.pollCount ? "listening and asking for a few values" : "listen only");
  while (interrupts == mark && !restart) {
    Event ev;
    if (xQueueReceive(events, &ev, pdMS_TO_TICKS(p.pollCount ? 10 : kProfileSendMs)) == pdTRUE) {
      const uint32_t now = nowMs();
      do {
        switch (ev.type) {
          case EvType::Rx:
            decoder.onFrame(ev.frame, now);
            break;
          case EvType::TxDone:
            txBusy = false;
            break;
          case EvType::TxFailed:
            txBusy = false;
            decoder.onTxFailed(now);
            break;
          case EvType::BusOff:
            ESP_LOGW(TAG, "bus off");
            restart = true;
            break;
        }
      } while (xQueueReceive(events, &ev, 0) == pdTRUE);
    }
    const uint32_t now = nowMs();
    // Ask only while the car's own frames are coming in: nothing is sent to a sleeping car or
    // onto a bus at another bitrate.
    const bool alive = askOnly ? decoder.answering(now) : decoder.fresh(now);
    const bool fresh = askOnly || alive;  // may ask
    if (alive) {
      freshAt = now;
      everAlive = true;
    }
    if (askOnly && now - freshAt > kAskQuietMs) break;  // the caller waits before trying again
    if (!askOnly && p.pollCount && !txBusy && (canSend ? now - freshAt > 2000 : fresh)) {
      canSend = !canSend;
      closeNode(node);
      node = openNode(p.bitrate, !canSend);
      ESP_LOGI(TAG, "%s", canSend ? "car is awake: asking too" : "car went quiet: listening only");
    }
    obd::CanFrame req;
    if (canSend && !txBusy && fresh && decoder.nextRequest(now, req)) {
      memcpy(txData, req.data, sizeof(txData));
      txFrame = {};
      txFrame.header.id = req.id;
      txFrame.header.dlc = 8;
      txFrame.buffer = txData;
      txFrame.buffer_len = sizeof(txData);
      if (twai_node_transmit(node, &txFrame, 0) == ESP_OK) {
        txBusy = true;
        txAt = now;
      } else {
        decoder.onTxFailed(now);
      }
    }
    if (txBusy && now - txAt > 500) {
      ESP_LOGW(TAG, "transmit stuck");
      restart = true;
    }
    if (now - sentAt < kProfileSendMs) continue;
    sentAt = now;
    readBatt();
    if (fuelResetAsked.exchange(false)) fuelMeter.reset();
    if (alive) {
      static char json[768];
      int64_t flow = 0, speed = 0;
      const bool haveFlow = decoder.fuelFlowMilli(now, flow);
      const bool haveSpeed = decoder.valueMilli("speed_kmh", now, speed);
      fuelMeter.update(now, haveFlow, flow, haveSpeed, speed);
      decoder.updateGear(now);
      // The totals only make sense for a car whose fuel flow is known.
      const size_t n = decoder.toJson(now, seq++, battMv, json, sizeof(json), p.pollCount ? &fuelMeter : nullptr);
      if (n) {
        app::sendUdp(CONFIG_DONGLE_OBD_UDP_PORT, json, n);
        app::bleLive('o', json, n);
        messages++;
      }
      setState(app::ObdState::Running);
      wrongBitrate = false;
    } else {
      // Bus errors with none of the profile's frames: most likely another bitrate. Not when
      // only asking: requests nobody acknowledges are errors too, and say nothing of the kind.
      if (now - checkedAt >= 1000) {
        wrongBitrate = !askOnly && busErrors - errors0 > 10;
        errors0 = busErrors;
        checkedAt = now;
      }
      setState(wrongBitrate ? app::ObdState::WrongBitrate : app::ObdState::Listening);
    }
  }
  closeNode(node);
  return everAlive;
}

// Polls until the engine gives up (nobody answers, or the ECU went away).
// Returns true if an ECU answered at some point.
static bool poll() {
  static uint8_t txData[8];
  static twai_frame_t txFrame;
  const uint32_t mark = interrupts;
  twai_node_handle_t node = openNode(CONFIG_DONGLE_CAN_BITRATE, false);
  engine.start();
  bool found = false;
  bool txBusy = false;
  uint32_t txAt = 0;
  uint32_t responses0 = engine.responses(), timeouts0 = engine.timeouts();

  while (!engine.stopped() && interrupts == mark) {
    uint32_t now = nowMs();
    engine.tick(now);
    obd::CanFrame req;
    if (!txBusy && engine.nextTx(now, req)) {
      memcpy(txData, req.data, sizeof(txData));
      txFrame = {};
      txFrame.header.id = req.id;
      txFrame.header.ide = req.ext;
      txFrame.header.dlc = 8;
      txFrame.buffer = txData;
      txFrame.buffer_len = sizeof(txData);
      if (twai_node_transmit(node, &txFrame, 0) == ESP_OK) {
        txBusy = true;
        txAt = now;
      } else {
        engine.onTxFailed(now);
      }
    }
    if (engine.running() && !found) {
      found = true;
      ecuId = engine.ecuId();
      setState(app::ObdState::Running);
      const uint8_t* m = engine.supportMask();
      ESP_LOGI(TAG, "ECU %lX (%d-bit ids, %d bit/s), PIDs 01-60: %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X",
               static_cast<unsigned long>(engine.ecuId()), engine.ext() ? 29 : 11, CONFIG_DONGLE_CAN_BITRATE,
               m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
    }
    if (engine.takeCycle()) {
      static char json[512];
      const size_t n = engine.toJson(now, seq++, CONFIG_DONGLE_CAN_BITRATE, battMv, json, sizeof(json));
      if (n) {
        app::sendUdp(CONFIG_DONGLE_OBD_UDP_PORT, json, n);
        app::bleLive('o', json, n);
        messages++;
      }
    }
    responses += engine.responses() - responses0;
    timeouts += engine.timeouts() - timeouts0;
    responses0 = engine.responses();
    timeouts0 = engine.timeouts();
    readBatt();

    // The controller neither sent the frame nor gave up on it: start over with a fresh node.
    if (txBusy && now - txAt > 500) {
      ESP_LOGW(TAG, "transmit stuck");
      break;
    }

    // Sleep until the answer (or the transmit result) arrives, at most until the engine's timeout.
    TickType_t wait = 1;
    if (engine.waiting()) {
      const int32_t left = static_cast<int32_t>(engine.deadlineMs() - now);
      wait = left > 0 ? pdMS_TO_TICKS(left) + 1 : 1;
    }
    Event ev;
    if (xQueueReceive(events, &ev, wait) != pdTRUE) continue;
    now = nowMs();
    bool busOff = false;
    do {
      switch (ev.type) {
        case EvType::Rx:
          engine.onRx(ev.frame, now);
          break;
        case EvType::TxDone:
          txBusy = false;
          break;
        case EvType::TxFailed:
          txBusy = false;
          engine.onTxFailed(now);
          break;
        case EvType::BusOff:
          busOff = true;
          break;
      }
    } while (xQueueReceive(events, &ev, 0) == pdTRUE);
    if (busOff) {
      ESP_LOGW(TAG, "bus off");
      break;
    }
  }
  closeNode(node);
  ecuId = 0;
  return found;
}

static void obdTask(void*) {
  uint32_t retryMs = kRetryMinMs;
  for (;;) {
    if (surveyRequested.exchange(false)) runSurvey();
    setState(app::ObdState::Listening);
    readBatt();
    const obd::Profile* p = profile;
    if (p && p->count) {
      follow(*p);
      continue;
    }
    // Everything has to be asked for (no profile, or one that is polls only): check the bus
    // first, and back off when nothing answers.
    const uint32_t mark = interrupts;
    const Bus bus = listen();
    if (bus == Bus::WrongBitrate) {
      setState(app::ObdState::WrongBitrate);
    } else if (p ? follow(*p) : poll()) {
      retryMs = kRetryMinMs;  // it was there a moment ago: look again soon
      continue;
    } else {
      setState(app::ObdState::NoAnswer);
    }
    // Wait before trying again, longer each time on a silent bus (a parked car should be left to sleep).
    for (uint32_t waited = 0; waited < retryMs && interrupts == mark; waited += 250) {
      vTaskDelay(pdMS_TO_TICKS(250));
      readBatt();
    }
    retryMs = bus == Bus::Alive ? kRetryMinMs : (retryMs * 2 > kRetryMaxMs ? kRetryMaxMs : retryMs * 2);
  }
}

// The profile name is kept in NVS (namespace "car", key "name"); none = OBD-II polling.
const char* app::carSet(const char* name) {
  const obd::Profile* p = nullptr;
  if (name[0] && !(p = obd::findProfile(name))) return "unknown car (see car-list)";
  nvs_handle_t h;
  if (nvs_open("car", NVS_READWRITE, &h) != ESP_OK) return "nvs open failed";
  const bool ok = (name[0] ? nvs_set_str(h, "name", name) : nvs_erase_all(h)) == ESP_OK && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  if (!ok) return "nvs write failed";
  profile = p;
  interrupts++;
  return nullptr;
}

void app::carList() {
  for (size_t i = 0; i < obd::kProfileCount; i++) {
    app::reply("CAR %s\t%s\t%lu bit/s\t%u values", obd::kProfiles[i].name, obd::kProfiles[i].title,
           static_cast<unsigned long>(obd::kProfiles[i].bitrate), static_cast<unsigned>(obd::kProfiles[i].count + obd::kProfiles[i].pollCount));
  }
}

void app::fuelReset() { fuelResetAsked = true; }

void app::canSurvey() {
  surveyRequested = true;
  interrupts++;
}

void app::obdStart() {
  nvs_handle_t h;
  if (nvs_open("car", NVS_READONLY, &h) == ESP_OK) {
    char name[32];
    size_t len = sizeof(name);
    if (nvs_get_str(h, "name", name, &len) == ESP_OK) {
      profile = obd::findProfile(name);
      if (!profile.load()) ESP_LOGW(TAG, "saved car \"%s\" is not in this firmware: OBD-II polling", name);
    }
    nvs_close(h);
  }
  gpio_reset_pin(kCanStandby);
  gpio_set_direction(kCanStandby, GPIO_MODE_OUTPUT);
  gpio_set_level(kCanStandby, 0);
  events = xQueueCreate(64, sizeof(Event));
  initBatt();
  xTaskCreate(obdTask, "obd", 4096, nullptr, 9, nullptr);
}
