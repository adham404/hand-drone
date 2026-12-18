#include "hd/protocol.h"

#include <math.h>
#include <string.h>

uint16_t hd_crc16(const uint8_t *b, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)b[i] << 8;
    for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static void w16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static uint16_t r16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); for (int i = 0; i < 4; i++) p[i] = (u >> (8 * i)) & 0xFF; }
static float rf(const uint8_t *p) { uint32_t u = 0; for (int i = 0; i < 4; i++) u |= (uint32_t)p[i] << (8 * i); float f; memcpy(&f, &u, 4); return f; }
static int16_t unit16(float v) {
  float c = v < -1 ? -1 : v > 1 ? 1 : v;
  return (int16_t)lrintf(c * 10000.0f);
}
static uint16_t mm16(float m) {
  float mm = m * 1000.0f;
  return mm < 0 ? 0 : mm > 65535 ? 65535 : (uint16_t)lrintf(mm);
}

static void header(uint8_t *b, uint8_t type, uint16_t seq) {
  w16(b, HD_MAGIC);
  b[2] = HD_VERSION;
  b[3] = type;
  w16(b + 4, seq);
}

static size_t finish(uint8_t *b, size_t len) {
  w16(b + len - 2, hd_crc16(b, len - 2));
  return len;
}

size_t hd_pack_cmd(const hd_cmd_t *c, uint8_t *b) {
  header(b, HD_PKT_CMD, c->seq);
  b[6] = c->mode;
  b[7] = c->event_id;
  b[8] = c->event;
  w16(b + 9, (uint16_t)unit16(c->roll));
  w16(b + 11, (uint16_t)unit16(c->pitch));
  w16(b + 13, (uint16_t)unit16(c->yaw));
  w16(b + 15, (uint16_t)unit16(c->climb));
  w16(b + 17, mm16(c->target_alt));
  w16(b + 19, c->band_batt_mv);
  return finish(b, HD_CMD_LEN);
}

size_t hd_pack_telem(const hd_telem_t *t, uint8_t *b) {
  header(b, HD_PKT_TELEM, t->seq);
  b[6] = t->fc_mode;
  b[7] = t->flags;
  float mm = t->alt * 1000.0f;
  w16(b + 8, (uint16_t)(int16_t)(mm < -32768 ? -32768 : mm > 32767 ? 32767 : lrintf(mm)));
  w16(b + 10, t->drone_batt_mv);
  b[12] = t->drone_batt_pct;
  b[13] = (uint8_t)t->rssi;
  b[14] = t->last_event_id;
  b[15] = b[16] = b[17] = 0;
  return finish(b, HD_TELEM_LEN);
}

size_t hd_pack_raw(const hd_raw_t *r, uint8_t *b) {
  header(b, HD_PKT_RAW, r->seq);
  for (int i = 0; i < 4; i++) wf(b + 6 + 4 * i, r->q[i]);
  wf(b + 22, r->h);
  b[26] = r->button ? 1 : 0;
  w16(b + 27, r->band_batt_mv);
  return finish(b, HD_RAW_LEN);
}

size_t hd_pack_pair_req(const hd_pair_req_t *p, uint8_t *b) {
  header(b, HD_PKT_PAIR_REQ, p->seq);
  memcpy(b + 6, p->mac, 6);
  return finish(b, HD_PAIR_REQ_LEN);
}

size_t hd_pack_pair_ack(const hd_pair_ack_t *p, uint8_t *b) {
  header(b, HD_PKT_PAIR_ACK, p->seq);
  memcpy(b + 6, p->mac, 6);
  memcpy(b + 12, p->lmk, 16);
  b[28] = p->channel;
  return finish(b, HD_PAIR_ACK_LEN);
}

int hd_packet_type(const uint8_t *b, size_t n) {
  if (n < 8 || r16(b) != HD_MAGIC || b[2] != HD_VERSION) return 0;
  static const size_t len[] = {0, HD_CMD_LEN, HD_TELEM_LEN, HD_RAW_LEN, HD_PAIR_REQ_LEN, HD_PAIR_ACK_LEN};
  int t = b[3];
  if (t < 1 || t > 5 || n != len[t]) return 0;
  if (r16(b + n - 2) != hd_crc16(b, n - 2)) return 0;
  return t;
}

bool hd_unpack_cmd(const uint8_t *b, size_t n, hd_cmd_t *c) {
  if (hd_packet_type(b, n) != HD_PKT_CMD) return false;
  c->seq = r16(b + 4);
  c->mode = b[6];
  c->event_id = b[7];
  c->event = b[8];
  c->roll = (int16_t)r16(b + 9) / 10000.0f;
  c->pitch = (int16_t)r16(b + 11) / 10000.0f;
  c->yaw = (int16_t)r16(b + 13) / 10000.0f;
  c->climb = (int16_t)r16(b + 15) / 10000.0f;
  c->target_alt = r16(b + 17) / 1000.0f;
  c->band_batt_mv = r16(b + 19);
  return true;
}

bool hd_unpack_telem(const uint8_t *b, size_t n, hd_telem_t *t) {
  if (hd_packet_type(b, n) != HD_PKT_TELEM) return false;
  t->seq = r16(b + 4);
  t->fc_mode = b[6];
  t->flags = b[7];
  t->alt = (int16_t)r16(b + 8) / 1000.0f;
  t->drone_batt_mv = r16(b + 10);
  t->drone_batt_pct = b[12];
  t->rssi = (int8_t)b[13];
  t->last_event_id = b[14];
  return true;
}

bool hd_unpack_raw(const uint8_t *b, size_t n, hd_raw_t *r) {
  if (hd_packet_type(b, n) != HD_PKT_RAW) return false;
  r->seq = r16(b + 4);
  for (int i = 0; i < 4; i++) r->q[i] = rf(b + 6 + 4 * i);
  r->h = rf(b + 22);
  r->button = b[26] != 0;
  r->band_batt_mv = r16(b + 27);
  return true;
}

bool hd_unpack_pair_req(const uint8_t *b, size_t n, hd_pair_req_t *p) {
  if (hd_packet_type(b, n) != HD_PKT_PAIR_REQ) return false;
  p->seq = r16(b + 4);
  memcpy(p->mac, b + 6, 6);
  return true;
}

bool hd_unpack_pair_ack(const uint8_t *b, size_t n, hd_pair_ack_t *p) {
  if (hd_packet_type(b, n) != HD_PKT_PAIR_ACK) return false;
  p->seq = r16(b + 4);
  memcpy(p->mac, b + 6, 6);
  memcpy(p->lmk, b + 12, 16);
  p->channel = b[28];
  return true;
}
