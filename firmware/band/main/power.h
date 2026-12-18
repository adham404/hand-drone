#pragma once
#include <stdbool.h>
#include <stdint.h>

void power_init(void);
uint16_t power_vbat_mv(void);   // the cell
bool power_on_usb(void);
void power_off(void);           // deep sleep; the button wakes the band
