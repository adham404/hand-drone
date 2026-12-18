#include "power.h"

#include "board.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_sleep.h"

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;

void power_init(void) {
  adc_oneshot_unit_init_cfg_t uc = {.unit_id = ADC_UNIT_1};
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&uc, &s_adc));
  adc_oneshot_chan_cfg_t cc = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
  ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CHANNEL_0, &cc)); // IO1 VBAT/2
  ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CHANNEL_1, &cc)); // IO2 VBUS/2
  adc_cali_curve_fitting_config_t cal = {.unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
  if (adc_cali_create_scheme_curve_fitting(&cal, &s_cali) != ESP_OK) s_cali = NULL;
}

static int read_mv(adc_channel_t ch) {
  int raw = 0, mv = 0;
  if (adc_oneshot_read(s_adc, ch, &raw) != ESP_OK) return 0;
  if (s_cali && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) return mv;
  return raw * 3100 / 4095;
}

uint16_t power_vbat_mv(void) { return (uint16_t)(2 * read_mv(ADC_CHANNEL_0)); }
bool power_on_usb(void) { return 2 * read_mv(ADC_CHANNEL_1) > 4000; }

void power_off(void) {
  ESP_LOGI("power", "off: press the button to wake");
  gpio_set_level(PIN_HAPTIC_EN, 0);
  gpio_set_level(PIN_LED, 0);
  rtc_gpio_pullup_en(PIN_BUTTON);
  esp_sleep_enable_ext0_wakeup(PIN_BUTTON, 0);
  esp_deep_sleep_start();
}
