#pragma once
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

esp_err_t haptics_init(i2c_master_bus_handle_t bus);
// The band's patterns (spec/control-mapping.md rule 7), from hd_output_t events bits (HD_EV_*).
void haptics_events(uint16_t events);
void haptics_warn(void); // low battery / weak link: one long buzz
