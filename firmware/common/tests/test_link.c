#include "hd/link_logic.h"
#include "hd/mapping.h"
#include "test.h"

int test_link(void) {
  hd_link_t l;
  hd_link_init(&l, NULL);
  hd_link_out_t o = hd_link_tick(&l, 0, false);
  CHECK(o.status == HD_LINK_NO_BAND && !o.rc_valid && !o.actions, "no band yet: nothing sent");

  hd_cmd_t c = {.mode = HD_LANDED};
  hd_link_on_cmd(&l, &c, 0.0);
  o = hd_link_tick(&l, 0.01, false);
  CHECK(o.status == HD_LINK_OK && !o.rc_valid && !o.actions, "landed: channels released");

  c = (hd_cmd_t){.mode = HD_PAUSED, .event = HD_EVENT_TAKEOFF, .event_id = 1, .climb = 1};
  hd_link_on_cmd(&l, &c, 1.0);
  o = hd_link_tick(&l, 1.0, false);
  CHECK((o.actions & (HD_ACT_MODE_LOITER | HD_ACT_ARM)) == (HD_ACT_MODE_LOITER | HD_ACT_ARM), "take-off: LOITER + arm");
  CHECK(o.rc_valid && o.rc[2] == 1000, "throttle held low until armed");
  hd_link_on_cmd(&l, &c, 1.02);
  o = hd_link_tick(&l, 1.02, false);
  CHECK(!(o.actions & HD_ACT_MODE_LOITER), "the repeated event is not acted on twice");
  hd_link_on_cmd(&l, &c, 2.0);
  o = hd_link_tick(&l, 2.0, false);
  CHECK(o.actions & HD_ACT_ARM, "arm retried after 1 s");
  hd_link_on_cmd(&l, &c, 2.1);
  o = hd_link_tick(&l, 2.1, true);
  CHECK(o.rc[2] == 2000 && o.rc[0] == 1500, "armed: climb command passes through (ch3 2000)");

  c = (hd_cmd_t){.mode = HD_ENGAGED, .event = HD_EVENT_ENGAGE, .event_id = 2, .pitch = 0.5f, .roll = -1.0f, .yaw = 0.2f};
  hd_link_on_cmd(&l, &c, 3.0);
  o = hd_link_tick(&l, 3.0, true);
  CHECK(o.rc[1] == 1250 && o.rc[0] == 1000 && o.rc[3] == 1600 && o.rc[2] == 1500,
        "engaged: pitch forward -> ch2 low, roll left -> ch1 low, yaw right -> ch4 high");

  o = hd_link_tick(&l, 3.15, true);
  CHECK(o.status == HD_LINK_OK, "150 ms without a packet is still OK");
  o = hd_link_tick(&l, 3.3, true);
  CHECK(o.status == HD_LINK_HOLD && o.rc[1] == 1500 && !o.actions, "300 ms: sticks centred, LOITER holds");
  o = hd_link_tick(&l, 4.2, true);
  CHECK(o.status == HD_LINK_LOST && (o.actions & HD_ACT_MODE_LAND), "1.2 s: LAND");
  o = hd_link_tick(&l, 4.3, true);
  CHECK(!(o.actions & HD_ACT_MODE_LAND), "LAND is sent once");

  c = (hd_cmd_t){.mode = HD_LANDED, .event = HD_EVENT_DISARM, .event_id = 3};
  hd_link_on_cmd(&l, &c, 5.0);
  o = hd_link_tick(&l, 5.0, true);
  CHECK(o.actions & HD_ACT_DISARM_FORCE, "double press: forced disarm");
  return 0;
}
