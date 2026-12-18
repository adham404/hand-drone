// Band board v0.1 pins (hardware/pcb/band/design.py, U1 = ESP32-S3-MINI-1).
#pragma once
#define PIN_BUTTON      0   // IO0: SW1 to GND, R14 pull-up; also the boot strap and the deep-sleep wake
#define PIN_VBAT_SENSE  1   // IO1, ADC1_CH0: VBAT / 2 (R7/R8 220k)
#define PIN_VBUS_SENSE  2   // IO2, ADC1_CH1: VBUS / 2 (R9/R10 100k)
#define PIN_I2C_SDA     4
#define PIN_I2C_SCL     5
#define PIN_IMU_INT     6   // LSM6DSL INT1 (gyro data ready)
#define PIN_BARO_INT    7   // LPS22DF INT_DRDY
#define PIN_HAPTIC_EN   8   // DRV2605L EN (low = standby)
#define PIN_HAPTIC_TRIG 9   // DRV2605L IN/TRIG (unused: held low)
#define PIN_LED         10  // D3, green, through R12 1k
#define I2C_ADDR_IMU    0x6A
#define I2C_ADDR_BARO   0x5C
#define I2C_ADDR_HAPTIC 0x5A
