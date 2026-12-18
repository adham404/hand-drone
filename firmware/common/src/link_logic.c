#include "hd/link_logic.h"
#include "hd/mapping.h"

#include <math.h>
#include <string.h>

const hd_link_cfg_t HD_LINK_DEFAULTS = {.hold_after = 0.2, .land_after = 1.0, .arm_retry = 1.0, .arm_tries = 3};

static uint16_t pwm(float v) {
  float c = v < -1 ? -1 : v > 1 ? 1 : v;
  return (uint16_t)lrintf(1500.0f + 500.0f * c);
}

void hd_link_rc(const hd_cmd_t *c, uint16_t rc[4]) {
  rc[0] = pwm(c->roll);
  rc[1] = pwm(-c->pitch);
  rc[2] = pwm(c->climb);
  rc[3] = pwm(c->yaw);
}

void hd_link_init(hd_link_t *l, const hd_link_cfg_t *cfg) {
  memset(l, 0, sizeof(*l));
  l->cfg = cfg ? *cfg : HD_LINK_DEFAULTS;
}

void hd_link_on_cmd(hd_link_t *l, const hd_cmd_t *c, double now) {
  l->cmd = *c;
  l->cmd_at = now;
  l->have_cmd = true;
}

static void centre(hd_link_out_t *o) {
  o->rc_valid = true;
  o->rc[0] = o->rc[1] = o->rc[2] = o->rc[3] = 1500;
}

hd_link_out_t hd_link_tick(hd_link_t *l, double now, bool fc_armed) {
  hd_link_out_t o = {0};
  // the flight controller disarmed by itself (landed): stop asking for arms
  if (l->was_armed && !fc_armed) l->wants_armed = false;
  l->was_armed = fc_armed;

  if (!l->have_cmd) {
    o.status = HD_LINK_NO_BAND;
    return o;
  }
  double age = now - l->cmd_at;

  if (age <= l->cfg.hold_after) {
    o.status = HD_LINK_OK;
    l->lost_land_sent = false;
    const hd_cmd_t *c = &l->cmd;
    // act once per event id (the band repeats the last event in every packet)
    if (c->event != HD_EVENT_NONE && (!l->have_event || c->event_id != l->last_event_id)) {
      l->have_event = true;
      l->last_event_id = c->event_id;
      if (c->event == HD_EVENT_TAKEOFF) {
        o.actions |= HD_ACT_MODE_LOITER | HD_ACT_ARM;
        l->wants_armed = true;
        l->arm_attempts = 1;
        l->next_arm_at = now + l->cfg.arm_retry;
      } else if (c->event == HD_EVENT_LAND) {
        o.actions |= HD_ACT_MODE_LAND;
      } else if (c->event == HD_EVENT_DISARM) {
        o.actions |= HD_ACT_DISARM_FORCE;
        l->wants_armed = false;
      }
    }
    if (l->wants_armed && !fc_armed && now >= l->next_arm_at && l->arm_attempts < l->cfg.arm_tries) {
      o.actions |= HD_ACT_ARM;
      l->arm_attempts++;
      l->next_arm_at = now + l->cfg.arm_retry;
    }
    if (c->mode == HD_PAUSED || c->mode == HD_ENGAGED) {
      o.rc_valid = true;
      hd_link_rc(c, o.rc);
      if (!fc_armed) o.rc[2] = 1000; // ArduCopter arms only with the throttle low
    } else if (c->mode == HD_LANDING) {
      centre(&o);
    } else if (l->wants_armed && !fc_armed) {
      centre(&o);
      o.rc[2] = 1000;
    } else {
      o.rc_valid = false; // landed: hand the channels back
    }
    return o;
  }

  centre(&o); // LOITER: centred sticks hold position and height
  if (age <= l->cfg.land_after) {
    o.status = HD_LINK_HOLD;
  } else {
    o.status = HD_LINK_LOST;
    if (fc_armed && !l->lost_land_sent) {
      o.actions |= HD_ACT_MODE_LAND;
      l->lost_land_sent = true;
    }
  }
  return o;
}
