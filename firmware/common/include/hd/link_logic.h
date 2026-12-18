// The link board's decisions (spec/protocol.md sections 4 and 5), free of ESP-IDF and MAVLink so the host tests
// can run them: band commands + flight controller state in, RC override values and MAVLink actions out.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "hd/protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

// ArduCopter flight modes (custom_mode)
enum { HD_COPTER_LOITER = 5, HD_COPTER_LAND = 9 };

// actions for the MAVLink side to send this tick
enum { HD_ACT_MODE_LOITER = 1, HD_ACT_MODE_LAND = 2, HD_ACT_ARM = 4, HD_ACT_DISARM_FORCE = 8 };

typedef enum { HD_LINK_NO_BAND, HD_LINK_OK, HD_LINK_HOLD, HD_LINK_LOST } hd_link_status_t;

typedef struct {
  double hold_after;  // s without a CMD: centre the sticks (LOITER holds)        default 0.2
  double land_after;  // s without a CMD: command LAND                            default 1.0
  double arm_retry;   // s between arm attempts after take-off                     default 1.0
  int arm_tries;      // attempts before giving up                                default 3
} hd_link_cfg_t;

extern const hd_link_cfg_t HD_LINK_DEFAULTS;

typedef struct {
  hd_link_cfg_t cfg;
  bool have_cmd;
  double cmd_at;
  hd_cmd_t cmd;
  bool have_event;
  uint8_t last_event_id;
  bool wants_armed;
  bool was_armed;
  int arm_attempts;
  double next_arm_at;
  bool lost_land_sent;
} hd_link_t;

typedef struct {
  hd_link_status_t status;
  bool rc_valid;      // false: release the overrides (send 0)
  uint16_t rc[4];     // ch1 roll, ch2 pitch, ch3 throttle, ch4 yaw (PWM us)
  uint8_t actions;    // HD_ACT_* bits
} hd_link_out_t;

void hd_link_init(hd_link_t *l, const hd_link_cfg_t *cfg);
// A valid CMD packet arrived at time now.
void hd_link_on_cmd(hd_link_t *l, const hd_cmd_t *c, double now);
// Called at 50 Hz with the flight controller's armed state.
hd_link_out_t hd_link_tick(hd_link_t *l, double now, bool fc_armed);
// Stick values for a command (pitch forward = low PWM on ArduPilot's channel 2).
void hd_link_rc(const hd_cmd_t *c, uint16_t rc[4]);

#ifdef __cplusplus
}
#endif
