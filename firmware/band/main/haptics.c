// DRV2605L driving the 8 mm ERM coin motor, with its built-in effect library A (TI SLOS854).
#include "haptics.h"

#include "board.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "hd/mapping.h"

static i2c_master_dev_handle_t s_dev;
static bool s_ok;

#define REG_MODE 0x01
#define REG_LIBRARY 0x03
#define REG_WAVESEQ1 0x04
#define REG_GO 0x0C
#define REG_FEEDBACK 0x1A

// library effects: 1 strong click, 10 double click, 14 strong buzz; 0x80 | n = wait n x 10 ms
static const uint8_t ENGAGE[] = {1, 0};
static const uint8_t PAUSE[] = {10, 0};
static const uint8_t LONG[] = {14, 0};
static const uint8_t FAIL[] = {1, 0x80 | 12, 1, 0x80 | 12, 1, 0};
static const uint8_t DISARM[] = {14, 0x80 | 12, 14, 0x80 | 12, 14, 0};

static esp_err_t wr(uint8_t reg, uint8_t v) {
  uint8_t b[2] = {reg, v};
  return i2c_master_transmit(s_dev, b, 2, 20);
}

esp_err_t haptics_init(i2c_master_bus_handle_t bus) {
  gpio_config_t io = {.pin_bit_mask = (1ULL << PIN_HAPTIC_EN) | (1ULL << PIN_HAPTIC_TRIG), .mode = GPIO_MODE_OUTPUT};
  gpio_config(&io);
  gpio_set_level(PIN_HAPTIC_TRIG, 0);
  gpio_set_level(PIN_HAPTIC_EN, 1);
  i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = I2C_ADDR_HAPTIC, .scl_speed_hz = 400000};
  ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dc, &s_dev));
  esp_err_t e = wr(REG_MODE, 0x00);           // out of standby, internal trigger
  if (e == ESP_OK) e = wr(REG_FEEDBACK, 0x36); // ERM, default brake and loop gain
  if (e == ESP_OK) e = wr(REG_LIBRARY, 1);     // ERM library A
  s_ok = e == ESP_OK;
  if (!s_ok) ESP_LOGW("haptics", "DRV2605L not answering");
  return e;
}

static void play(const uint8_t *seq) {
  if (!s_ok) return;
  for (int i = 0; i < 8; i++) {
    wr(REG_WAVESEQ1 + i, seq[i]);
    if (!seq[i]) break;
  }
  wr(REG_GO, 1);
}

void haptics_events(uint16_t ev) {
  if (ev & HD_EV_DISARM) play(DISARM);
  else if (ev & (HD_EV_TAKEOFF | HD_EV_LAND | HD_EV_SETUP_DONE)) play(LONG);
  else if (ev & (HD_EV_PAUSE | HD_EV_SETUP)) play(PAUSE);
  else if (ev & (HD_EV_ENGAGE | HD_EV_SETUP_READY)) play(ENGAGE);
  else if (ev & HD_EV_SETUP_FAIL) play(FAIL);
}

void haptics_warn(void) { play(LONG); }
