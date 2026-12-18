// The band's sensor fusion: hand orientation from the IMU (Mahony filter), hand height from vertical acceleration
// and the barometer (second-order complementary filter). Pure C, host-tested.
#pragma once
#include <stdbool.h>
#include "hd/mapping.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  hd_quat_t q;            // sensor frame -> world (z up); yaw is relative (no magnetometer)
  double kp, ki;
  double ix, iy, iz;      // integral of the error: the gyro bias estimate
} hd_ahrs_t;

void hd_ahrs_init(hd_ahrs_t *a, double kp, double ki);
// Start level with gravity: q from one accelerometer sample (any units).
void hd_ahrs_align(hd_ahrs_t *a, double ax, double ay, double az);
// gyro in rad/s, accel in any units (only its direction is used), dt in s
void hd_ahrs_update(hd_ahrs_t *a, double gx, double gy, double gz, double ax, double ay, double az, double dt);
// world-frame vertical acceleration in m/s^2 (gravity removed), from an accel sample in g
double hd_ahrs_vertical_accel(const hd_ahrs_t *a, double ax_g, double ay_g, double az_g);

typedef struct {
  double h, v;            // m, m/s (relative to the first baro reading)
  double k1, k2;          // 1/s, 1/s^2
  bool init;
  double p0;              // Pa at h = 0
} hd_height_t;

void hd_height_init(hd_height_t *f, double omega); // k1 = 2 omega, k2 = omega^2
void hd_height_predict(hd_height_t *f, double a_up, double dt);
void hd_height_baro(hd_height_t *f, double pressure_pa, double dt);
double hd_pressure_altitude(double p, double p0); // m

// Sensor frame -> hand frame. The band PCB's IMU axes (x along the board's long side, y toward the antenna, z up)
// are turned into the hand frame of spec/control-mapping.md (x fingers, y left, z up): the band's y is the hand's x.
// Verify on the bench (firmware/README.md, "IMU axes"): flat and still, then tilt the fingers down: pitch must rise.
hd_quat_t hd_sensor_to_hand(hd_quat_t q_sensor_world);

#ifdef __cplusplus
}
#endif
