// OBD-II over the WiCAN OBD's CAN transceiver: moves frames between the TWAI controller and
// obd::Engine (components/obd, which decides what to ask and reads the answers), and broadcasts
// the result as one JSON datagram per poll cycle.
//
// The dongle is a guest on the car's bus:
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
#include "obd.h"
#include "sdkconfig.h"

static const char* TAG = "obd";

// WiCAN OBD (hardware v3.00), from MeatPi's wican-fw hw_config.h / sleep_mode.c.
static constexpr gpio_num_t kCanTx = GPIO_NUM_0;
static constexpr gpio_num_t kCanRx = GPIO_NUM_3;
static constexpr gpio_num_t kCanStandby = GPIO_NUM_6;       // low = transceiver active
static constexpr adc_channel_t kBattChannel = ADC_CHANNEL_4;  // GPIO4, behind a 100k / 16k divider
static constexpr int kBattMul = 116, kBattDiv = 16;

static constexpr uint32_t kListenMs = 300;
static constexpr uint32_t kRetryMinMs = 1000, kRetryMaxMs = 8000;

// ---------------------------------------------------------------------------
// Status shared with main.cpp

static std::atomic<app::ObdState> state{app::ObdState::Listening};
static std::atomic<uint32_t> ecuId{0};
static std::atomic<uint32_t> canFrames{0}, busErrors{0}, rxOverflow{0};
static std::atomic<uint32_t> responses{0}, timeouts{0}, messages{0};
static std::atomic<int> battMv{-1};

app::ObdStatus app::obdStatus() {
  return {state, ecuId, canFrames, busErrors, responses, timeouts, messages, battMv};
}

const char* app::obdStateName(ObdState s) {
  static const char* const kNames[] = {"listening", "wrong_bitrate", "no_answer", "running"};
  return kNames[static_cast<int>(s)];
}

static void setState(app::ObdState s) {
  if (state.exchange(s) != s) ESP_LOGI(TAG, "%s", app::obdStateName(s));
  app::setLed(app::Led::Active, s == app::ObdState::Running);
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
  // On many cars the OBD port carries all of the powertrain traffic (thousands of frames a
  // second). Only answers from ECUs (11-bit 7E8-7EF, 29-bit 18DAF1xx) go on to the task.
  const uint32_t id = f.header.id;
  if (f.header.rtr) return false;
  if (f.header.ide ? (id & 0x1FFFFF00) != 0x18DAF100 : (id & 0x7F8) != 0x7E8) return false;
  Event ev = {};
  ev.type = EvType::Rx;
  ev.frame.id = id;
  ev.frame.ext = f.header.ide;
  ev.frame.len = f.header.dlc < 8 ? f.header.dlc : 8;
  memcpy(ev.frame.data, data, ev.frame.len);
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

static twai_node_handle_t openNode(bool listenOnly) {
  twai_onchip_node_config_t cfg = {};
  cfg.io_cfg.tx = kCanTx;
  cfg.io_cfg.rx = kCanRx;
  cfg.io_cfg.quanta_clk_out = GPIO_NUM_NC;
  cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
  cfg.bit_timing.bitrate = CONFIG_DONGLE_CAN_BITRATE;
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
  twai_node_handle_t node = openNode(true);
  vTaskDelay(pdMS_TO_TICKS(kListenMs));
  closeNode(node);
  if (canFrames != frames0) return Bus::Alive;
  return busErrors != errors0 ? Bus::WrongBitrate : Bus::Silent;
}

static obd::Engine engine;

// Polls until the engine gives up (nobody answers, or the ECU went away).
// Returns true if an ECU answered at some point.
static bool poll() {
  static uint8_t txData[8];
  static twai_frame_t txFrame;
  static uint32_t seq = 0;
  twai_node_handle_t node = openNode(false);
  engine.start();
  bool found = false;
  bool txBusy = false;
  uint32_t txAt = 0;
  uint32_t responses0 = engine.responses(), timeouts0 = engine.timeouts();

  while (!engine.stopped()) {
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
      ESP_LOGI(TAG, "ECU %lX (%d-bit ids, %d bit/s)", static_cast<unsigned long>(engine.ecuId()),
               engine.ext() ? 29 : 11, CONFIG_DONGLE_CAN_BITRATE);
    }
    if (engine.takeCycle()) {
      static char json[512];
      const size_t n = engine.toJson(now, seq++, CONFIG_DONGLE_CAN_BITRATE, battMv, json, sizeof(json));
      if (n) {
        app::sendUdp(CONFIG_DONGLE_OBD_UDP_PORT, json, n);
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
    setState(app::ObdState::Listening);
    readBatt();
    const Bus bus = listen();
    if (bus == Bus::WrongBitrate) {
      setState(app::ObdState::WrongBitrate);
    } else if (poll()) {
      retryMs = kRetryMinMs;  // it was there a moment ago: look again soon
      continue;
    } else {
      setState(app::ObdState::NoAnswer);
    }
    // Wait before trying again, longer each time on a silent bus (a parked car should be left to sleep).
    for (uint32_t waited = 0; waited < retryMs; waited += 250) {
      vTaskDelay(pdMS_TO_TICKS(250));
      readBatt();
    }
    retryMs = bus == Bus::Alive ? kRetryMinMs : (retryMs * 2 > kRetryMaxMs ? kRetryMaxMs : retryMs * 2);
  }
}

void app::obdStart() {
  gpio_reset_pin(kCanStandby);
  gpio_set_direction(kCanStandby, GPIO_MODE_OUTPUT);
  gpio_set_level(kCanStandby, 0);
  events = xQueueCreate(32, sizeof(Event));
  initBatt();
  xTaskCreate(obdTask, "obd", 4096, nullptr, 9, nullptr);
}
