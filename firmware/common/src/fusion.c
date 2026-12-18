#include "hd/fusion.h"

#include <math.h>

void hd_ahrs_init(hd_ahrs_t *a, double kp, double ki) {
  *a = (hd_ahrs_t){.q = {1, 0, 0, 0}, .kp = kp, .ki = ki};
}

void hd_ahrs_align(hd_ahrs_t *a, double ax, double ay, double az) {
  double n = sqrt(ax * ax + ay * ay + az * az);
  if (n <= 0) return;
  ax /= n; ay /= n; az /= n;
  // the rotation that takes the measured up vector (ax, ay, az) in the sensor frame to world z
  double roll = atan2(ay, az), pitch = atan2(-ax, sqrt(ay * ay + az * az));
  double cr = cos(roll / 2), sr = sin(roll / 2), cp = cos(pitch / 2), sp = sin(pitch / 2);
  a->q = hd_qnorm((hd_quat_t){cr * cp, sr * cp, cr * sp, -sr * sp});
}

void hd_ahrs_update(hd_ahrs_t *a, double gx, double gy, double gz, double ax, double ay, double az, double dt) {
  hd_quat_t q = a->q;
  double n = sqrt(ax * ax + ay * ay + az * az);
  if (n > 1e-9) {
    ax /= n; ay /= n; az /= n;
    // world up seen in the sensor frame, from the current estimate
    double vx = 2 * (q.x * q.z - q.w * q.y);
    double vy = 2 * (q.w * q.x + q.y * q.z);
    double vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
    double ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
    a->ix += a->ki * ex * dt;
    a->iy += a->ki * ey * dt;
    a->iz += a->ki * ez * dt;
    gx += a->kp * ex + a->ix;
    gy += a->kp * ey + a->iy;
    gz += a->kp * ez + a->iz;
  }
  hd_quat_t dq = hd_qmul(q, (hd_quat_t){0, gx, gy, gz});
  q.w += 0.5 * dq.w * dt;
  q.x += 0.5 * dq.x * dt;
  q.y += 0.5 * dq.y * dt;
  q.z += 0.5 * dq.z * dt;
  a->q = hd_qnorm(q);
}

double hd_ahrs_vertical_accel(const hd_ahrs_t *a, double ax, double ay, double az) {
  hd_quat_t q = a->q;
  // world z component of the sensor-frame vector: third row of the rotation matrix
  double r20 = 2 * (q.x * q.z - q.w * q.y), r21 = 2 * (q.y * q.z + q.w * q.x), r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
  return (r20 * ax + r21 * ay + r22 * az - 1.0) * 9.80665;
}

void hd_height_init(hd_height_t *f, double omega) {
  *f = (hd_height_t){.k1 = 2 * omega, .k2 = omega * omega};
}

void hd_height_predict(hd_height_t *f, double a_up, double dt) {
  if (!f->init) return;
  f->h += f->v * dt + 0.5 * a_up * dt * dt;
  f->v += a_up * dt;
}

double hd_pressure_altitude(double p, double p0) { return 44330.0 * (1.0 - pow(p / p0, 0.190295)); }

void hd_height_baro(hd_height_t *f, double p, double dt) {
  if (!f->init) {
    f->init = true;
    f->p0 = p;
    f->h = f->v = 0;
    return;
  }
  double e = hd_pressure_altitude(p, f->p0) - f->h;
  f->h += f->k1 * e * dt;
  f->v += f->k2 * e * dt;
}

hd_quat_t hd_sensor_to_hand(hd_quat_t q) {
  // hand axes in the sensor frame: hand x = sensor y, hand y = -sensor x, hand z = sensor z: +90 deg about z
  const double s = sqrt(0.5);
  return hd_qmul(q, (hd_quat_t){s, 0, 0, s});
}
