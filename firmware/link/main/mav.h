// MAVLink to ArduPilot: the link board acts as a ground station (sysid 255, compid 190).
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  bool seen;            // a HEARTBEAT from the autopilot
  int64_t heartbeat_us;
  bool armed;
  uint32_t custom_mode;
  float alt;            // -LOCAL_POSITION_NED.z, m
  uint16_t batt_mv;
  int8_t batt_pct;
  bool ekf_ok, flow_ok, range_ok;
} fc_state_t;

void mav_init(void);
void mav_poll(void);                       // read and parse what the FC sent
const fc_state_t *mav_fc(void);
void mav_heartbeat(void);
void mav_request_streams(void);
void mav_rc_override(const uint16_t rc[4], bool valid);
void mav_set_mode(uint32_t custom_mode);
void mav_arm(bool arm, bool force);
