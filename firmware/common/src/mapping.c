// C port of spec/reference/control_mapping.mjs. Keep it line-by-line: same names, same order.
#include "hd/mapping.h"

#include <math.h>
#include <string.h>

const hd_params_t HD_DEFAULT_PARAMS = {
    .tilt_deadzone_deg = 8, .tilt_max_deg = 35, .twist_deadzone_deg = 10, .twist_max_deg = 45, .expo = 0.3,
    .height_gain = 5, .alt_min = 0.3, .alt_max = 3.0, .takeoff_alt = 1.0, .climb_kp = 1.0,
    .palm_down_cos = 0.6, .palm_up_cos = -0.3, .engage_hold_s = 0.3, .button_hold_s = 1.0,
    .double_press_s = 0.4, .landed_alt = 0.05,
};

#define DEG (M_PI / 180.0)

static double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

void hd_init(hd_state_t *s) {
  memset(s, 0, sizeof(*s));
  s->mode = HD_LANDED;
}

hd_quat_t hd_qnorm(hd_quat_t q) {
  double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (n == 0) n = 1;
  return (hd_quat_t){q.w / n, q.x / n, q.y / n, q.z / n};
}

hd_quat_t hd_qconj(hd_quat_t q) { return (hd_quat_t){q.w, -q.x, -q.y, -q.z}; }

hd_quat_t hd_qmul(hd_quat_t a, hd_quat_t b) {
  return (hd_quat_t){
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

void hd_qto_euler(hd_quat_t q, double *yaw, double *pitch, double *roll) {
  *roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
  *pitch = asin(clampd(2 * (q.w * q.y - q.z * q.x), -1, 1));
  *yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

double hd_hand_up_dot(hd_quat_t q) { return 1 - 2 * (q.x * q.x + q.y * q.y); }

double hd_curve(double angle, double deadzone_deg, double max_deg, double expo) {
  double a = fabs(angle) / DEG;
  double t = clampd((a - deadzone_deg) / (max_deg - deadzone_deg), 0, 1);
  double shaped = (1 - expo) * t + expo * t * t * t;
  if (shaped == 0) return 0;
  return angle < 0 ? -shaped : shaped;
}

typedef enum { BTN_NONE, BTN_HOLD, BTN_DOUBLE } btn_ev_t;

static btn_ev_t button_event(hd_state_t *s, bool pressed, double t, const hd_params_t *p) {
  btn_ev_t ev = BTN_NONE;
  if (pressed && !s->btn_down) {
    if (s->last_short_release_set && t - s->last_short_release_at <= p->double_press_s) {
      ev = BTN_DOUBLE;
      s->last_short_release_set = false;
      s->btn_hold_fired = true;
    } else {
      s->btn_hold_fired = false;
    }
    s->btn_down = true;
    s->btn_down_at = t;
  } else if (pressed && s->btn_down) {
    if (!s->btn_hold_fired && t - s->btn_down_at >= p->button_hold_s) {
      ev = BTN_HOLD;
      s->btn_hold_fired = true;
    }
  } else if (!pressed && s->btn_down) {
    bool is_short = !s->btn_hold_fired && t - s->btn_down_at <= p->double_press_s;
    s->last_short_release_set = is_short;
    if (is_short) s->last_short_release_at = t;
    s->btn_down = false;
  }
  return ev;
}

hd_output_t hd_step(hd_state_t *s, const hd_input_t *in, const hd_params_t *p) {
  uint8_t events = 0;
  hd_quat_t q = hd_qnorm(in->q);
  double up = hd_hand_up_dot(q);
  btn_ev_t ev = button_event(s, in->button, in->t, p);

  bool flying = s->mode == HD_PAUSED || s->mode == HD_ENGAGED;

  if (ev == BTN_DOUBLE && s->mode != HD_LANDED) {
    s->mode = HD_LANDED;
    s->target_alt = 0;
    s->has_q0 = false;
    s->palm_down_since_set = false;
    events |= HD_EV_DISARM;
  } else if (ev == BTN_HOLD && s->mode == HD_LANDED) {
    s->mode = HD_PAUSED;
    s->target_alt = p->takeoff_alt;
    s->palm_down_since_set = false;
    events |= HD_EV_TAKEOFF;
  } else if (ev == BTN_HOLD && flying) {
    s->mode = HD_LANDING;
    s->has_q0 = false;
    events |= HD_EV_LAND;
  }

  if (s->mode == HD_PAUSED && !events) {
    if (up > p->palm_down_cos) {
      if (!s->palm_down_since_set) {
        s->palm_down_since_set = true;
        s->palm_down_since = in->t;
      }
      if (in->t - s->palm_down_since >= p->engage_hold_s) {
        s->mode = HD_ENGAGED;
        s->has_q0 = true;
        s->q0 = q;
        s->h0 = in->h;
        s->alt0 = s->target_alt;
        events |= HD_EV_ENGAGE;
      }
    } else {
      s->palm_down_since_set = false;
    }
  } else if (s->mode == HD_ENGAGED && up < p->palm_up_cos) {
    s->mode = HD_PAUSED;
    s->has_q0 = false;
    s->palm_down_since_set = false;
    events |= HD_EV_PAUSE;
  }

  if (s->mode == HD_LANDING && in->drone_alt < p->landed_alt) {
    s->mode = HD_LANDED;
    s->target_alt = 0;
  }

  hd_output_t o = {0};
  if (s->mode == HD_ENGAGED && s->has_q0) {
    hd_quat_t rel = hd_qmul(hd_qconj(s->q0), q);
    double yaw, pitch, roll;
    hd_qto_euler(rel, &yaw, &pitch, &roll);
    o.pitch = hd_curve(pitch, p->tilt_deadzone_deg, p->tilt_max_deg, p->expo);
    o.roll = hd_curve(roll, p->tilt_deadzone_deg, p->tilt_max_deg, p->expo);
    o.yaw = 0 - hd_curve(yaw, p->twist_deadzone_deg, p->twist_max_deg, p->expo);
    s->target_alt = clampd(s->alt0 + p->height_gain * (in->h - s->h0), p->alt_min, p->alt_max);
  }
  if (s->mode == HD_ENGAGED || s->mode == HD_PAUSED) {
    o.climb = clampd(p->climb_kp * (s->target_alt - in->drone_alt), -1, 1);
  }
  o.mode = s->mode;
  o.target_alt = s->target_alt;
  o.events = events;
  return o;
}
