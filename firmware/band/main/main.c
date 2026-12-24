// Hand-Drone band firmware (ESP32-S3).
//
//   sensor task  400 Hz  LSM6DSL -> Mahony filter (hand orientation); vertical accel + LPS22DF -> hand height
//   control task 100 Hz  button + orientation + height -> control mapping (common/src/mapping.c, the same code
//                        the simulator runs) -> CMD over ESP-NOW, RAW over USB, haptics, light
//   radio callback       TELEM from the link board (the drone's altitude for the mapping's climb loop)
//
// Pairing: wake the band with the button and keep holding it for 5 s, within 30 s of powering the link board.
#include <math.h>
#include <string.h>

#include "board.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "haptics.h"
#include "hd/fusion.h"
#include "hd/mapping.h"
#include "hd/protocol.h"
#include "hd_radio.h"
#include "nvs.h"
#include "power.h"
#include "sensors.h"

static const char *TAG = "band";

#define SENSOR_PERIOD_US 2500
#define CONTROL_PERIOD_US 10000
#define PAIR_HOLD_S 5.0
#define AUTO_OFF_S (5 * 60.0)

static TaskHandle_t s_sensor_task, s_control_task;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static hd_quat_t s_q = {1, 0, 0, 0};   // sensor -> world
static double s_h;                      // hand height, m
static double s_motion;                 // |gyro| low-passed, rad/s

static volatile bool s_have_telem;
static volatile int64_t s_telem_at_us;
static hd_telem_t s_telem;
static volatile bool s_pair_acked;
static hd_pair_ack_t s_pair_ack;

static double now_s(void) { return esp_timer_get_time() / 1e6; }

static void on_radio(const uint8_t mac[6], const uint8_t *data, int len, int rssi) {
  hd_telem_t t;
  hd_pair_ack_t a;
  if (hd_unpack_telem(data, len, &t)) {
    portENTER_CRITICAL(&s_lock);
    s_telem = t;
    s_telem_at_us = esp_timer_get_time();
    s_have_telem = true;
    portEXIT_CRITICAL(&s_lock);
  } else if (hd_unpack_pair_ack(data, len, &a)) {
    s_pair_ack = a;
    s_pair_acked = true;
  }
}

static void tick_sensor(void *arg) { xTaskNotifyGive(s_sensor_task); }
static void tick_control(void *arg) { xTaskNotifyGive(s_control_task); }

static void sensor_task(void *arg) {
  hd_ahrs_t ahrs;
  hd_height_t height;
  hd_ahrs_init(&ahrs, 1.0, 0.02);
  hd_height_init(&height, 2.0);
  imu_sample_t s;
  // gyro bias and level from 1 s of stillness (the band lies still while it powers up)
  double bx = 0, by = 0, bz = 0, ax = 0, ay = 0, az = 0;
  int n = 0;
  for (int i = 0; i < 400; i++) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (imu_read(&s) != ESP_OK) continue;
    bx += s.gx; by += s.gy; bz += s.gz; ax += s.ax; ay += s.ay; az += s.az;
    n++;
  }
  if (n) { bx /= n; by /= n; bz /= n; hd_ahrs_align(&ahrs, ax, ay, az); }
  ESP_LOGI(TAG, "gyro bias %.4f %.4f %.4f rad/s", bx, by, bz);
  int k = 0;
  double motion = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const double dt = SENSOR_PERIOD_US / 1e6;
    if (imu_read(&s) == ESP_OK) {
      double gx = s.gx - bx, gy = s.gy - by, gz = s.gz - bz;
      hd_ahrs_update(&ahrs, gx, gy, gz, s.ax, s.ay, s.az, dt);
      hd_height_predict(&height, hd_ahrs_vertical_accel(&ahrs, s.ax, s.ay, s.az), dt);
      motion += (sqrt(gx * gx + gy * gy + gz * gz) - motion) * 0.01;
    }
    if (++k % 8 == 0) { // 50 Hz
      float p, t;
      if (baro_read(&p, &t) == ESP_OK && p > 30000) hd_height_baro(&height, p, 8 * dt);
    }
    portENTER_CRITICAL(&s_lock);
    s_q = ahrs.q;
    s_h = height.h;
    s_motion = motion;
    portEXIT_CRITICAL(&s_lock);
  }
}

static void led(bool on) { gpio_set_level(PIN_LED, on); }

static void pairing(void) {
  ESP_LOGI(TAG, "pairing: power the link board now (it accepts a band for 30 s after power-up)");
  uint8_t b[HD_PAIR_REQ_LEN];
  hd_pair_req_t r = {0};
  hd_radio_own_mac(r.mac);
  double t0 = now_s();
  while (!s_pair_acked && now_s() - t0 < 60) {
    r.seq++;
    hd_pack_pair_req(&r, b);
    hd_radio_broadcast(b, sizeof b);
    led((r.seq & 1) != 0);
    vTaskDelay(pdMS_TO_TICKS(200));
  }
  if (s_pair_acked) {
    hd_radio_set_peer(s_pair_ack.mac, s_pair_ack.lmk);
    haptics_events(HD_EV_TAKEOFF); // long buzz: paired
  } else {
    ESP_LOGW(TAG, "pairing timed out");
    haptics_events(HD_EV_DISARM);
  }
}

// Which way is forward for this user (hd_state_t.forward), learned by a double press while landed.
static double load_forward(void) {
  nvs_handle_t h;
  int32_t mrad = 0;
  if (nvs_open("hd_band", NVS_READONLY, &h) == ESP_OK) {
    if (nvs_get_i32(h, "forward_mrad", &mrad) != ESP_OK) mrad = 0;
    nvs_close(h);
  }
  double f = mrad / 1000.0;
  return fabs(f) <= HD_DEFAULT_PARAMS.setup_max_deg * M_PI / 180.0 ? f : 0;
}

static void save_forward(double f) {
  nvs_handle_t h;
  esp_err_t e = nvs_open("hd_band", NVS_READWRITE, &h);
  if (e == ESP_OK) {
    e = nvs_set_i32(h, "forward_mrad", (int32_t)lround(f * 1000));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
  }
  if (e != ESP_OK) ESP_LOGW(TAG, "forward direction not saved: %s", esp_err_to_name(e));
}

static uint8_t event_code(uint16_t ev) {
  if (ev & HD_EV_DISARM) return HD_EVENT_DISARM;
  if (ev & HD_EV_TAKEOFF) return HD_EVENT_TAKEOFF;
  if (ev & HD_EV_LAND) return HD_EVENT_LAND;
  if (ev & HD_EV_PAUSE) return HD_EVENT_PAUSE;
  if (ev & HD_EV_ENGAGE) return HD_EVENT_ENGAGE;
  return HD_EVENT_NONE;
}

static void control_task(void *arg) {
  hd_state_t st;
  hd_init(&st, load_forward());
  ESP_LOGI(TAG, "forward is %.0f deg from the fingers", st.forward * 180 / M_PI);
  hd_cmd_t cmd = {0};
  hd_raw_t raw = {0};
  uint8_t buf[HD_RAW_LEN];
  // The wake press must be released before the button reaches the mapping; held for 5 s it starts pairing.
  bool armed_button = false;
  double boot = now_s(), last_activity = boot, last_link_warn = 0, last_batt_warn = 0;
  uint16_t vbat = power_vbat_mv();
  int n = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    double t = now_s();
    bool pressed = gpio_get_level(PIN_BUTTON) == 0;
    if (!armed_button) {
      if (!pressed) armed_button = true;
      else if (t - boot > PAIR_HOLD_S) { pairing(); armed_button = false; boot = now_s(); }
      pressed = false;
    }

    hd_quat_t q;
    double h, motion;
    portENTER_CRITICAL(&s_lock);
    q = s_q; h = s_h; motion = s_motion;
    bool fresh = s_have_telem && esp_timer_get_time() - s_telem_at_us < 500000;
    double drone_alt = s_telem.alt;
    portEXIT_CRITICAL(&s_lock);
    // without telemetry the climb loop has no altitude: use the target, so the command stays neutral
    if (!fresh) drone_alt = st.target_alt;

    hd_input_t in = {.t = t, .q = hd_sensor_to_hand(q), .h = h, .button = pressed, .drone_alt = drone_alt};
    hd_output_t o = hd_step(&st, &in, &HD_DEFAULT_PARAMS);
    if (o.events) {
      uint8_t code = event_code(o.events);
      if (code != HD_EVENT_NONE) { // the setup's events stay on the band
        cmd.event_id++;
        cmd.event = code;
      }
      haptics_events(o.events);
      ESP_LOGI(TAG, "event 0x%03x (id %u), mode %d", o.events, cmd.event_id, o.mode);
      if (o.events & HD_EV_SETUP_DONE) {
        save_forward(st.forward); // landed, so the short stall of a flash write is harmless
        ESP_LOGI(TAG, "forward is now %.0f deg from the fingers", st.forward * 180 / M_PI);
      }
    }
    cmd.seq++;
    cmd.mode = (uint8_t)o.mode;
    cmd.roll = (float)o.roll; cmd.pitch = (float)o.pitch; cmd.yaw = (float)o.yaw; cmd.climb = (float)o.climb;
    cmd.target_alt = (float)o.target_alt;
    cmd.band_batt_mv = vbat;
    uint8_t cb[HD_CMD_LEN];
    hd_pack_cmd(&cmd, cb);
    hd_radio_send(cb, sizeof cb);

    // the simulator's input: raw hand orientation and height, 100 Hz over USB
    raw.seq++;
    raw.q[0] = (float)in.q.w; raw.q[1] = (float)in.q.x; raw.q[2] = (float)in.q.y; raw.q[3] = (float)in.q.z;
    raw.h = (float)h; raw.button = pressed; raw.band_batt_mv = vbat;
    hd_pack_raw(&raw, buf);
    usb_serial_jtag_write_bytes(buf, sizeof buf, 0);

    // light: blinking = landed, on = flying, fast blink = not paired
    bool flying = o.mode == HD_PAUSED || o.mode == HD_ENGAGED;
    if (!hd_radio_has_peer()) led((n / 10) % 2);
    else led(flying || o.mode == HD_LANDING ? 1 : (n % 100) < 5);

    if (++n % 100 == 0) vbat = power_vbat_mv();
    if (flying && !fresh && t - last_link_warn > 3) { haptics_warn(); last_link_warn = t; }
    if (vbat > 2500 && vbat < 3400 && t - last_batt_warn > 30) { haptics_warn(); last_batt_warn = t; }
    if (pressed || flying || motion > 0.5) last_activity = t;
    if (o.mode == HD_LANDED && t - last_activity > AUTO_OFF_S && !power_on_usb()) power_off();
  }
}

void app_main(void) {
  gpio_config_t out = {.pin_bit_mask = 1ULL << PIN_LED, .mode = GPIO_MODE_OUTPUT};
  gpio_config(&out);
  gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_BUTTON, .mode = GPIO_MODE_INPUT}; // R14 pulls it up
  gpio_config(&in);
  power_init();

  i2c_master_bus_handle_t bus;
  if (sensors_init(&bus) != ESP_OK) {
    ESP_LOGE(TAG, "sensors missing: check the I2C bus (firmware/README.md, Bring-up)");
  }
  haptics_init(bus);
  ESP_ERROR_CHECK(hd_radio_init(on_radio));
  usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&uc));

  xTaskCreatePinnedToCore(sensor_task, "sensor", 4096, NULL, 10, &s_sensor_task, 1);
  xTaskCreatePinnedToCore(control_task, "control", 6144, NULL, 9, &s_control_task, 0);
  esp_timer_handle_t ts, tc;
  esp_timer_create_args_t a1 = {.callback = tick_sensor, .name = "sensor"};
  esp_timer_create_args_t a2 = {.callback = tick_control, .name = "control"};
  ESP_ERROR_CHECK(esp_timer_create(&a1, &ts));
  ESP_ERROR_CHECK(esp_timer_create(&a2, &tc));
  ESP_ERROR_CHECK(esp_timer_start_periodic(ts, SENSOR_PERIOD_US));
  ESP_ERROR_CHECK(esp_timer_start_periodic(tc, CONTROL_PERIOD_US));
  ESP_LOGI(TAG, "running");
}
