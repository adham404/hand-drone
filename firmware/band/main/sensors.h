#pragma once
#include <stdbool.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct { float gx, gy, gz; float ax, ay, az; } imu_sample_t; // rad/s, g (IMU axes)

esp_err_t sensors_init(i2c_master_bus_handle_t *bus_out);
esp_err_t imu_read(imu_sample_t *s);
esp_err_t baro_read(float *pressure_pa, float *temp_c);
