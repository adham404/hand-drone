// LSM6DSL (IMU) and LPS22DF (barometer) on the shared I2C bus.
// Register values from the ST datasheets (LSM6DSL DS11938, LPS22DF DS13988): check them at bring-up
// (firmware/README.md, "Bring-up") with the WHO_AM_I reads this file logs.
#include "sensors.h"

#include <math.h>
#include "board.h"
#include "esp_log.h"

static const char *TAG = "sensors";
static i2c_master_dev_handle_t s_imu, s_baro;

#define LSM_WHO_AM_I 0x0F  // reads 0x6A
#define LSM_INT1_CTRL 0x0D
#define LSM_CTRL1_XL 0x10
#define LSM_CTRL2_G 0x11
#define LSM_CTRL3_C 0x12
#define LSM_OUTX_L_G 0x22  // gyro x,y,z then accel x,y,z: 12 bytes
#define LPS_WHO_AM_I 0x0F  // reads 0xB4
#define LPS_CTRL_REG1 0x10
#define LPS_CTRL_REG2 0x11
#define LPS_PRESS_OUT_XL 0x28  // 3 bytes pressure, 2 bytes temperature

// 833 Hz, +-4 g (0.122 mg/LSB); 833 Hz, 1000 dps (35 mdps/LSB)
#define ACC_LSB_G (0.122e-3f)
#define GYRO_LSB_RAD (35e-3f * (float)M_PI / 180.0f)

static esp_err_t wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t v) {
  uint8_t b[2] = {reg, v};
  return i2c_master_transmit(d, b, 2, 20);
}
static esp_err_t rd(i2c_master_dev_handle_t d, uint8_t reg, uint8_t *b, size_t n) {
  return i2c_master_transmit_receive(d, &reg, 1, b, n, 20);
}

esp_err_t sensors_init(i2c_master_bus_handle_t *bus_out) {
  i2c_master_bus_config_t bc = {
      .i2c_port = 0, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL, .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = false, // R4/R5 4.7k on the board
  };
  i2c_master_bus_handle_t bus;
  ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
  *bus_out = bus;
  i2c_device_config_t imu = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = I2C_ADDR_IMU, .scl_speed_hz = 400000};
  i2c_device_config_t baro = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = I2C_ADDR_BARO, .scl_speed_hz = 400000};
  ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &imu, &s_imu));
  ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &baro, &s_baro));

  uint8_t id = 0;
  rd(s_imu, LSM_WHO_AM_I, &id, 1);
  ESP_LOGI(TAG, "LSM6DSL WHO_AM_I 0x%02x (0x6A expected)", id);
  if (id != 0x6A) return ESP_ERR_NOT_FOUND;
  ESP_ERROR_CHECK(wr(s_imu, LSM_CTRL3_C, 0x44));   // BDU, auto-increment
  ESP_ERROR_CHECK(wr(s_imu, LSM_CTRL1_XL, 0x78));  // 833 Hz, +-4 g
  ESP_ERROR_CHECK(wr(s_imu, LSM_CTRL2_G, 0x78));   // 833 Hz, 1000 dps
  ESP_ERROR_CHECK(wr(s_imu, LSM_INT1_CTRL, 0x02)); // gyro data ready on INT1

  rd(s_baro, LPS_WHO_AM_I, &id, 1);
  ESP_LOGI(TAG, "LPS22DF WHO_AM_I 0x%02x (0xB4 expected)", id);
  if (id != 0xB4) return ESP_ERR_NOT_FOUND;
  ESP_ERROR_CHECK(wr(s_baro, LPS_CTRL_REG2, 0x18)); // low-pass filter on, BDU
  ESP_ERROR_CHECK(wr(s_baro, LPS_CTRL_REG1, 0x2B)); // 50 Hz, 32 samples averaged
  return ESP_OK;
}

esp_err_t imu_read(imu_sample_t *s) {
  uint8_t b[12];
  esp_err_t e = rd(s_imu, LSM_OUTX_L_G, b, 12);
  if (e != ESP_OK) return e;
  int16_t v[6];
  for (int i = 0; i < 6; i++) v[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
  s->gx = v[0] * GYRO_LSB_RAD; s->gy = v[1] * GYRO_LSB_RAD; s->gz = v[2] * GYRO_LSB_RAD;
  s->ax = v[3] * ACC_LSB_G; s->ay = v[4] * ACC_LSB_G; s->az = v[5] * ACC_LSB_G;
  return ESP_OK;
}

esp_err_t baro_read(float *p, float *t) {
  uint8_t b[5];
  esp_err_t e = rd(s_baro, LPS_PRESS_OUT_XL, b, 5);
  if (e != ESP_OK) return e;
  uint32_t u = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16);
  int32_t raw = (int32_t)(u << 8) >> 8; // 24-bit two's complement
  *p = raw / 4096.0f * 100.0f; // hPa -> Pa
  *t = (int16_t)(b[3] | (b[4] << 8)) / 100.0f;
  return ESP_OK;
}
