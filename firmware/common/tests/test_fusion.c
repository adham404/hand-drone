#include <math.h>
#include "hd/fusion.h"
#include "test.h"

#define D2R (M_PI / 180.0)

// accelerometer reading (in g) of a sensor whose orientation is q (sensor -> world): world up in the sensor frame
static void gravity_in_sensor(hd_quat_t q, double *ax, double *ay, double *az) {
  *ax = 2 * (q.x * q.z - q.w * q.y);
  *ay = 2 * (q.w * q.x + q.y * q.z);
  *az = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
}

int test_fusion(void) {
  hd_ahrs_t a;
  hd_ahrs_init(&a, 1.0, 0.05);
  hd_ahrs_align(&a, 0.2, -0.3, 0.93);
  double n = sqrt(0.2 * 0.2 + 0.3 * 0.3 + 0.93 * 0.93);
  CHECK(fabs(hd_ahrs_vertical_accel(&a, 0.2 / n, -0.3 / n, 0.93 / n)) < 1e-6,
        "aligned to a tilted accelerometer: no vertical acceleration left");

  // turn the sensor at 90 deg/s about its x axis for 0.5 s (to 45 deg), with a gyro bias of 1 deg/s on z
  hd_ahrs_init(&a, 1.0, 0.05);
  hd_quat_t truth = {1, 0, 0, 0};
  double dt = 1.0 / 400;
  for (int i = 0; i < 4000; i++) { // 10 s: settle with the bias, still
    double ax, ay, az;
    gravity_in_sensor(truth, &ax, &ay, &az);
    hd_ahrs_update(&a, 0, 0, 1.0 * D2R, ax, ay, az, dt);
  }
  for (int i = 0; i < 200; i++) {
    double w = 90 * D2R;
    truth = hd_qnorm(hd_qmul(truth, (hd_quat_t){cos(w * dt / 2), sin(w * dt / 2), 0, 0}));
    double ax, ay, az;
    gravity_in_sensor(truth, &ax, &ay, &az);
    hd_ahrs_update(&a, w, 0, 1.0 * D2R, ax, ay, az, dt);
  }
  double y1, p1, r1;
  hd_qto_euler(a.q, &y1, &p1, &r1);
  CHECK(fabs(r1 / D2R - 45) < 1.5, "follows a 45 deg roll within 1.5 deg");
  // tilt never drifts: 60 s still with the bias
  for (int i = 0; i < 24000; i++) {
    double ax, ay, az;
    gravity_in_sensor(truth, &ax, &ay, &az);
    hd_ahrs_update(&a, 0, 0, 1.0 * D2R, ax, ay, az, dt);
  }
  hd_qto_euler(a.q, &y1, &p1, &r1);
  CHECK(fabs(r1 / D2R - 45) < 0.5 && fabs(p1 / D2R) < 0.5, "tilt holds over 60 s with a 1 deg/s gyro bias");

  // sensor -> hand: flat band (identity) is a flat hand; fingers down = sensor tilted about its -x... pitch must rise
  hd_quat_t h = hd_sensor_to_hand((hd_quat_t){1, 0, 0, 0});
  CHECK(hd_hand_up_dot(h) > 0.999, "flat band = flat hand (palm down)");
  // the band's y axis (toward the fingers) tipped down 20 deg: rotation about the band's -x axis... i.e. +x by -20
  hd_quat_t tip = {cos(-10 * D2R), sin(-10 * D2R), 0, 0};
  double yw, pt, rl;
  hd_quat_t hand = hd_qmul(hd_qconj(hd_sensor_to_hand((hd_quat_t){1, 0, 0, 0})), hd_sensor_to_hand(tip));
  hd_qto_euler(hand, &yw, &pt, &rl);
  CHECK(fabs(pt / D2R - 20) < 1e-6, "fingers tipped down 20 deg on the band -> hand pitch +20 (forward)");

  // height: stand still 10 s, then lift 10 cm in 1 s (smooth), baro with 3 cm noise
  hd_height_t f;
  hd_height_init(&f, 2.0);
  double p0 = 101325, z = 0, v = 0;
  unsigned seed = 1;
  for (int i = 0; i < 400 * 14; i++) {
    double t = i * dt, acc = 0;
    if (t >= 10 && t < 11) acc = 0.1 * 2 * M_PI * sin(2 * M_PI * (t - 10)); // 0 -> 0.1 m, smooth
    v += acc * dt;
    z += v * dt;
    hd_height_predict(&f, acc, dt);
    if (i % 8 == 0) {
      seed = seed * 1103515245 + 12345;
      double noise = (((seed >> 16) & 0x7FFF) / 32767.0 - 0.5) * 0.06 * 1.7;
      double p = p0 * pow(1 - (z + noise) / 44330.0, 1 / 0.190295);
      hd_height_baro(&f, p, 8 * dt);
    }
  }
  CHECK(fabs(f.h - 0.1) < 0.03, "hand lifted 10 cm reads 10 +- 3 cm");
  return 0;
}
