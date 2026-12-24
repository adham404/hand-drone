// The C mapping against spec/fixtures/control-mapping.json (as fixtures_data.h).
#include <math.h>
#include <stdio.h>

#include "fixtures_data.h"
#include "hd/mapping.h"
#include "test.h"

int test_mapping(void) {
  int failed = 0;
  for (int k = 0; k < FX_COUNT; k++) {
    const fx_scenario_t *sc = &fx_scenarios[k];
    hd_state_t s;
    hd_init(&s, 0);
    int bad = 0;
    for (int i = 0; i < sc->n && !bad; i++) {
      const fx_tick_t *f = &sc->ticks[i];
      hd_input_t in = {f->t, {f->qw, f->qx, f->qy, f->qz}, f->h, f->button != 0, f->alt};
      hd_output_t o = hd_step(&s, &in, &HD_DEFAULT_PARAMS);
      double d[5] = {o.roll - f->roll, o.pitch - f->pitch, o.yaw - f->yaw, o.climb - f->climb, o.target_alt - f->target};
      for (int j = 0; j < 5; j++) if (fabs(d[j]) > FX_TOLERANCE) bad = 1;
      if ((int)o.mode != f->mode || o.events != f->events) bad = 1;
      if (bad) printf("  FAIL %s tick %d: mode %d/%d events %d/%d pitch %.4f/%.4f\n", sc->name, i, o.mode, f->mode,
                      o.events, f->events, o.pitch, f->pitch);
    }
    CHECK(!bad, sc->name);
    failed += bad;
  }
  return failed;
}
