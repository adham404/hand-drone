// C port of spec/reference/control_mapping.mjs (the source of truth). Must reproduce
// spec/fixtures/control-mapping.json within 1e-4: `make -C firmware test`.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { double w, x, y, z; } hd_quat_t;

typedef struct {
  double tilt_deadzone_deg, tilt_max_deg, twist_deadzone_deg, twist_max_deg, expo;
  double height_gain, alt_min, alt_max, takeoff_alt, climb_kp;
  double palm_down_cos, palm_up_cos, engage_hold_s, button_hold_s, double_press_s, landed_alt;
} hd_params_t;

extern const hd_params_t HD_DEFAULT_PARAMS;

typedef enum { HD_LANDED = 0, HD_PAUSED = 1, HD_ENGAGED = 2, HD_LANDING = 3 } hd_mode_t;

// events, as bits (one tick can carry at most one in practice; the field allows more)
enum { HD_EV_TAKEOFF = 1 << 0, HD_EV_ENGAGE = 1 << 1, HD_EV_PAUSE = 1 << 2, HD_EV_LAND = 1 << 3, HD_EV_DISARM = 1 << 4 };

typedef struct {
  hd_mode_t mode;
  double target_alt;
  bool has_q0;
  hd_quat_t q0;
  double h0, alt0;
  bool palm_down_since_set;
  double palm_down_since;
  bool btn_down;
  double btn_down_at;
  bool btn_hold_fired;
  bool last_short_release_set;
  double last_short_release_at;
} hd_state_t;

typedef struct { double t; hd_quat_t q; double h; bool button; double drone_alt; } hd_input_t;

typedef struct {
  hd_mode_t mode;
  double roll, pitch, yaw, climb, target_alt;
  uint8_t events; // HD_EV_* bits, in the order takeoff/engage/pause/land/disarm
} hd_output_t;

void hd_init(hd_state_t *s);
// One control tick (100 Hz). `s` is updated in place.
hd_output_t hd_step(hd_state_t *s, const hd_input_t *in, const hd_params_t *p);

// helpers shared with the fusion code
hd_quat_t hd_qnorm(hd_quat_t q);
hd_quat_t hd_qmul(hd_quat_t a, hd_quat_t b);
hd_quat_t hd_qconj(hd_quat_t q);
void hd_qto_euler(hd_quat_t q, double *yaw, double *pitch, double *roll);
double hd_hand_up_dot(hd_quat_t q);
double hd_curve(double angle, double deadzone_deg, double max_deg, double expo);

#ifdef __cplusplus
}
#endif
