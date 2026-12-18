// Hand-Drone link board firmware (ESP32-C6): band commands over ESP-NOW in, MAVLink RC overrides and mode
// commands to ArduPilot out, telemetry back to the band. The decisions are common/src/link_logic.c (host-tested).
//
// Pairing: for 30 s after power-up (or after a press of SW2/BOOT) the board accepts the first band that asks.
#include <string.h>

#include "board.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hd/link_logic.h"
#include "hd/protocol.h"
#include "hd_radio.h"
#include "mav.h"

static const char *TAG = "link";
#define PAIR_WINDOW_S 30.0

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_new_cmd;
static hd_cmd_t s_cmd;
static int8_t s_rssi;
static volatile bool s_pair_req;
static uint8_t s_pair_mac[6];
static double s_pair_until;

static double now_s(void) { return esp_timer_get_time() / 1e6; }

static void on_radio(const uint8_t mac[6], const uint8_t *data, int len, int rssi) {
  hd_cmd_t c;
  hd_pair_req_t r;
  if (hd_unpack_cmd(data, len, &c)) {
    uint8_t peer[6];
    hd_radio_peer(peer);
    if (!hd_radio_has_peer() || memcmp(peer, mac, 6) != 0) return; // only the paired band
    portENTER_CRITICAL(&s_lock);
    s_cmd = c;
    s_rssi = (int8_t)rssi;
    s_new_cmd = true;
    portEXIT_CRITICAL(&s_lock);
  } else if (hd_unpack_pair_req(data, len, &r) && now_s() < s_pair_until && !s_pair_req) {
    memcpy(s_pair_mac, mac, 6);
    s_pair_req = true;
  }
}

static void do_pairing(void) {
  hd_pair_ack_t a = {.seq = 1, .channel = HD_RADIO_CHANNEL};
  hd_radio_own_mac(a.mac);
  esp_fill_random(a.lmk, sizeof a.lmk);
  uint8_t b[HD_PAIR_ACK_LEN];
  hd_pack_pair_ack(&a, b);
  for (int i = 0; i < 5; i++) { // a few times: the band may miss one
    hd_radio_send_plain(s_pair_mac, b, sizeof b);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  hd_radio_set_peer(s_pair_mac, a.lmk);
  s_pair_until = 0;
  s_pair_req = false;
}

static uint8_t telem_flags(const fc_state_t *fc, hd_link_status_t st) {
  uint8_t f = 0;
  if (fc->armed) f |= HD_TF_ARMED;
  if (fc->ekf_ok) f |= HD_TF_EKF_OK;
  if (fc->flow_ok) f |= HD_TF_FLOW_OK;
  if (fc->range_ok) f |= HD_TF_RANGE_OK;
  if (st == HD_LINK_LOST || fc->custom_mode == HD_COPTER_LAND) f |= HD_TF_FAILSAFE;
  return f;
}

static void led_status(int n, hd_link_status_t st, bool fc_seen) {
  bool on;
  if (now_s() < s_pair_until) on = (n / 5) % 2;              // pairing window: fast blink
  else if (!fc_seen) on = (n / 50) % 2 && (n % 50) < 5;        // no flight controller: short blips
  else if (st == HD_LINK_OK) on = true;                        // flying link: steady
  else on = (n / 25) % 2;                                      // FC seen, no band: slow blink
  gpio_set_level(PIN_LED, on);
}

void app_main(void) {
  gpio_config_t out = {.pin_bit_mask = 1ULL << PIN_LED, .mode = GPIO_MODE_OUTPUT};
  gpio_config(&out);
  gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_BOOT, .mode = GPIO_MODE_INPUT}; // R2 pulls it up
  gpio_config(&in);
  ESP_ERROR_CHECK(hd_radio_init(on_radio));
  mav_init();
  s_pair_until = now_s() + PAIR_WINDOW_S;

  hd_link_t link;
  hd_link_init(&link, &HD_LINK_DEFAULTS);
  hd_telem_t tel = {0};
  uint8_t last_event = 0;
  bool released = true;
  TickType_t wake = xTaskGetTickCount();
  for (int n = 0;; n++) { // 50 Hz
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    double t = now_s();
    if (gpio_get_level(PIN_BOOT) == 0) s_pair_until = t + PAIR_WINDOW_S;
    if (s_pair_req) do_pairing();

    mav_poll();
    const fc_state_t *fc = mav_fc();
    bool fc_alive = fc->seen && esp_timer_get_time() - fc->heartbeat_us < 3000000;

    if (s_new_cmd) {
      hd_cmd_t c;
      portENTER_CRITICAL(&s_lock);
      c = s_cmd;
      s_new_cmd = false;
      portEXIT_CRITICAL(&s_lock);
      hd_link_on_cmd(&link, &c, t);
      last_event = c.event_id;
    }
    hd_link_out_t o = hd_link_tick(&link, t, fc_alive && fc->armed);

    if (fc_alive) {
      if (o.actions & HD_ACT_DISARM_FORCE) mav_arm(false, true);
      if (o.actions & HD_ACT_MODE_LAND) mav_set_mode(HD_COPTER_LAND);
      if (o.actions & HD_ACT_MODE_LOITER) mav_set_mode(HD_COPTER_LOITER);
      if (o.actions & HD_ACT_ARM) mav_arm(true, false);
      if (o.rc_valid) { mav_rc_override(o.rc, true); released = false; }
      else if (!released) { mav_rc_override(o.rc, false); released = true; } // hand the channels back once
      if (o.actions) ESP_LOGI(TAG, "actions 0x%02x, status %d", o.actions, o.status);
    }
    if (n % 50 == 0) mav_heartbeat();              // 1 Hz: we are the GCS; silence = GCS failsafe on the FC
    if (fc_alive && n % 250 == 0) mav_request_streams(); // every 5 s, in case the FC rebooted

    if (n % 5 == 0 && hd_radio_has_peer()) {       // 10 Hz telemetry to the band
      tel.seq++;
      tel.fc_mode = (uint8_t)fc->custom_mode;
      tel.flags = telem_flags(fc, o.status);
      tel.alt = fc->alt;
      tel.drone_batt_mv = fc->batt_mv;
      tel.drone_batt_pct = fc->batt_pct < 0 ? 0 : (uint8_t)fc->batt_pct;
      tel.rssi = s_rssi;
      tel.last_event_id = last_event;
      uint8_t b[HD_TELEM_LEN];
      hd_pack_telem(&tel, b);
      if (fc_alive) hd_radio_send(b, sizeof b); // no FC, no telemetry: the band keeps its climb loop neutral
    }
    led_status(n, o.status, fc_alive);
  }
}
