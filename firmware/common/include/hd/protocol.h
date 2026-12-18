// Packets of spec/protocol.md. Explicit little-endian (de)serialisation, no packed structs.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HD_MAGIC 0x4448u
#define HD_VERSION 1u

enum { HD_PKT_CMD = 1, HD_PKT_TELEM = 2, HD_PKT_RAW = 3, HD_PKT_PAIR_REQ = 4, HD_PKT_PAIR_ACK = 5 };
enum { HD_CMD_LEN = 23, HD_TELEM_LEN = 20, HD_RAW_LEN = 31, HD_PAIR_REQ_LEN = 14, HD_PAIR_ACK_LEN = 31 };
// the one event a CMD packet carries (spec/protocol.md section 1)
enum { HD_EVENT_NONE = 0, HD_EVENT_TAKEOFF = 1, HD_EVENT_ENGAGE = 2, HD_EVENT_PAUSE = 3, HD_EVENT_LAND = 4, HD_EVENT_DISARM = 5 };
// TELEM flags
enum { HD_TF_ARMED = 1, HD_TF_EKF_OK = 2, HD_TF_FLOW_OK = 4, HD_TF_RANGE_OK = 8, HD_TF_FAILSAFE = 16, HD_TF_MANUAL = 32 };

typedef struct {
  uint16_t seq;
  uint8_t mode, event_id, event;
  float roll, pitch, yaw, climb; // -1..1
  float target_alt;              // m
  uint16_t band_batt_mv;
} hd_cmd_t;

typedef struct {
  uint16_t seq;
  uint8_t fc_mode, flags;
  float alt;                     // m
  uint16_t drone_batt_mv;
  uint8_t drone_batt_pct;
  int8_t rssi;
  uint8_t last_event_id;
} hd_telem_t;

typedef struct {
  uint16_t seq;
  float q[4]; // w, x, y, z
  float h;
  bool button;
  uint16_t band_batt_mv;
} hd_raw_t;

typedef struct { uint16_t seq; uint8_t mac[6]; } hd_pair_req_t;
typedef struct { uint16_t seq; uint8_t mac[6]; uint8_t lmk[16]; uint8_t channel; } hd_pair_ack_t;

uint16_t hd_crc16(const uint8_t *b, size_t n); // CRC-16/CCITT-FALSE

size_t hd_pack_cmd(const hd_cmd_t *c, uint8_t *out);
size_t hd_pack_telem(const hd_telem_t *t, uint8_t *out);
size_t hd_pack_raw(const hd_raw_t *r, uint8_t *out);
size_t hd_pack_pair_req(const hd_pair_req_t *p, uint8_t *out);
size_t hd_pack_pair_ack(const hd_pair_ack_t *p, uint8_t *out);

// Return the packet type (HD_PKT_*) if b holds a valid packet of that type and length, else 0.
int hd_packet_type(const uint8_t *b, size_t n);
bool hd_unpack_cmd(const uint8_t *b, size_t n, hd_cmd_t *c);
bool hd_unpack_telem(const uint8_t *b, size_t n, hd_telem_t *t);
bool hd_unpack_raw(const uint8_t *b, size_t n, hd_raw_t *r);
bool hd_unpack_pair_req(const uint8_t *b, size_t n, hd_pair_req_t *p);
bool hd_unpack_pair_ack(const uint8_t *b, size_t n, hd_pair_ack_t *p);

#ifdef __cplusplus
}
#endif
