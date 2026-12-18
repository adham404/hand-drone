#include "mav.h"

#include <string.h>
#include "board.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "ardupilotmega/mavlink.h" // ArduPilot's dialect: common + EKF_STATUS_REPORT

#define MY_SYS 255
#define MY_COMP MAV_COMP_ID_MISSIONPLANNER

static fc_state_t s_fc;
static uint8_t s_target_sys = 1, s_target_comp = 1;
static mavlink_status_t s_status;
static mavlink_message_t s_rx;

static void send(const mavlink_message_t *m) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t n = mavlink_msg_to_send_buffer(buf, m);
  uart_write_bytes(FC_UART, buf, n);
}

void mav_init(void) {
  uart_config_t c = {.baud_rate = FC_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                     .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
  ESP_ERROR_CHECK(uart_driver_install(FC_UART, 2048, 2048, 0, NULL, 0));
  ESP_ERROR_CHECK(uart_param_config(FC_UART, &c));
  ESP_ERROR_CHECK(uart_set_pin(FC_UART, PIN_FC_TX, PIN_FC_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

const fc_state_t *mav_fc(void) { return &s_fc; }

static void handle(const mavlink_message_t *m) {
  switch (m->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      if (m->compid != MAV_COMP_ID_AUTOPILOT1) break;
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(m, &hb);
      if (hb.type == MAV_TYPE_GCS) break;
      s_target_sys = m->sysid;
      s_target_comp = m->compid;
      s_fc.seen = true;
      s_fc.heartbeat_us = esp_timer_get_time();
      s_fc.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
      s_fc.custom_mode = hb.custom_mode;
      break;
    }
    case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
      s_fc.alt = -mavlink_msg_local_position_ned_get_z(m);
      break;
    case MAVLINK_MSG_ID_SYS_STATUS:
      s_fc.batt_mv = mavlink_msg_sys_status_get_voltage_battery(m);
      s_fc.batt_pct = mavlink_msg_sys_status_get_battery_remaining(m);
      break;
    case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
      uint16_t f = mavlink_msg_ekf_status_report_get_flags(m);
      s_fc.ekf_ok = (f & EKF_ATTITUDE) && (f & EKF_VELOCITY_HORIZ) && (f & EKF_POS_VERT_AGL);
      s_fc.flow_ok = (f & EKF_POS_HORIZ_REL) != 0;
      break;
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      mavlink_distance_sensor_t d;
      mavlink_msg_distance_sensor_decode(m, &d);
      s_fc.range_ok = d.current_distance >= d.min_distance && d.current_distance <= d.max_distance;
      break;
    }
    default:
      break;
  }
}

void mav_poll(void) {
  uint8_t buf[256];
  int n;
  while ((n = uart_read_bytes(FC_UART, buf, sizeof buf, 0)) > 0) {
    for (int i = 0; i < n; i++)
      if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &s_rx, &s_status)) handle(&s_rx);
  }
}

void mav_heartbeat(void) {
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(MY_SYS, MY_COMP, &m, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
  send(&m);
}

static void command_long(uint16_t cmd, float p1, float p2, float p3) {
  mavlink_message_t m;
  mavlink_msg_command_long_pack(MY_SYS, MY_COMP, &m, s_target_sys, s_target_comp, cmd, 0, p1, p2, p3, 0, 0, 0, 0);
  send(&m);
}

void mav_request_streams(void) {
  // spec/protocol.md section 5: what the band needs, at 10 Hz (status at 2 Hz)
  command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_LOCAL_POSITION_NED, 100000, 0);
  command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_DISTANCE_SENSOR, 100000, 0);
  command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_SYS_STATUS, 500000, 0);
  command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_EKF_STATUS_REPORT, 500000, 0);
}

void mav_rc_override(const uint16_t rc[4], bool valid) {
  // 0 hands a channel back to the RC receiver, UINT16_MAX leaves it alone (MAVLink RC_CHANNELS_OVERRIDE)
  uint16_t c[4];
  for (int i = 0; i < 4; i++) c[i] = valid ? rc[i] : 0;
  const uint16_t K = UINT16_MAX;
  mavlink_message_t m;
  mavlink_msg_rc_channels_override_pack(MY_SYS, MY_COMP, &m, s_target_sys, s_target_comp, c[0], c[1], c[2], c[3],
                                        K, K, K, K, K, K, K, K, K, K, K, K, K, K);
  send(&m);
}

void mav_set_mode(uint32_t custom_mode) {
  command_long(MAV_CMD_DO_SET_MODE, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (float)custom_mode, 0);
}

void mav_arm(bool arm, bool force) {
  command_long(MAV_CMD_COMPONENT_ARM_DISARM, arm ? 1.0f : 0.0f, force ? 21196.0f : 0.0f, 0);
}
