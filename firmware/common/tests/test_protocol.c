#include <string.h>
#include "hd/protocol.h"
#include "test.h"

int test_protocol(void) {
  CHECK(hd_crc16((const uint8_t *)"123456789", 9) == 0x29B1, "CRC-16/CCITT-FALSE check value 0x29B1");
  uint8_t b[64];
  hd_cmd_t c = {.seq = 7, .mode = 2, .event_id = 3, .event = 2, .roll = 0.5f, .pitch = -0.25f, .yaw = 1.0f,
                .climb = -1.0f, .target_alt = 1.234f, .band_batt_mv = 3900};
  CHECK(hd_pack_cmd(&c, b) == HD_CMD_LEN, "CMD is 23 bytes");
  hd_cmd_t d;
  CHECK(hd_unpack_cmd(b, HD_CMD_LEN, &d) && d.event_id == 3 && NEAR(d.roll, 0.5f, 1e-4) && NEAR(d.pitch, -0.25f, 1e-4)
        && NEAR(d.target_alt, 1.234f, 1e-3) && d.band_batt_mv == 3900, "CMD round-trips");
  b[10] ^= 1;
  CHECK(!hd_unpack_cmd(b, HD_CMD_LEN, &d), "a corrupted CMD is refused");
  hd_telem_t t = {.seq = 1, .fc_mode = 5, .flags = HD_TF_ARMED | HD_TF_EKF_OK, .alt = -0.5f, .drone_batt_mv = 15800,
                  .drone_batt_pct = 80, .rssi = -61, .last_event_id = 9};
  hd_telem_t u;
  CHECK(hd_pack_telem(&t, b) == HD_TELEM_LEN && hd_unpack_telem(b, HD_TELEM_LEN, &u) && NEAR(u.alt, -0.5f, 1e-3)
        && u.rssi == -61 && u.flags == t.flags, "TELEM is 20 bytes and round-trips");
  hd_raw_t r = {.seq = 2, .q = {0.7071f, 0, 0, 0.7071f}, .h = 0.12f, .button = true, .band_batt_mv = 3700};
  hd_raw_t s;
  CHECK(hd_pack_raw(&r, b) == HD_RAW_LEN && hd_unpack_raw(b, HD_RAW_LEN, &s) && s.button && NEAR(s.q[3], 0.7071f, 1e-6),
        "RAW is 31 bytes and round-trips (the simulator parses the same bytes)");
  hd_pair_ack_t a = {.seq = 1, .mac = {1, 2, 3, 4, 5, 6}, .lmk = {9}, .channel = 6}, a2;
  CHECK(hd_pack_pair_ack(&a, b) == HD_PAIR_ACK_LEN && hd_unpack_pair_ack(b, HD_PAIR_ACK_LEN, &a2) && a2.channel == 6
        && memcmp(a2.mac, a.mac, 6) == 0, "PAIR_ACK round-trips");
  CHECK(hd_packet_type(b, HD_PAIR_ACK_LEN - 1) == 0, "a short packet is refused");
  return 0;
}
