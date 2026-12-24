// Writes spec/fixtures/control-mapping.json as a C header for the firmware's host test
// (firmware/common/tests/fixtures_data.h). Run by `make -C firmware test`.
import { readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";

const fx = JSON.parse(readFileSync(fileURLToPath(new URL("../fixtures/control-mapping.json", import.meta.url)), "utf8"));
const out = process.argv[2];
const MODES = { LANDED: 0, PAUSED: 1, ENGAGED: 2, LANDING: 3 };
const EV = { takeoff: 1, engage: 2, pause: 4, land: 8, disarm: 16, setup: 32, setupReady: 64, setupDone: 128, setupFail: 256 };
const n = (v) => (Number.isInteger(v) ? `${v}.0` : `${v}`);
let s = `// generated from spec/fixtures/control-mapping.json by spec/tools/fixtures-to-c.mjs: do not edit\n#pragma once\n`;
s += `typedef struct { double t, qw, qx, qy, qz, h; int button; double alt; int mode; double roll, pitch, yaw, climb, target; int events; } fx_tick_t;\n`;
s += `typedef struct { const char *name; int n; const fx_tick_t *ticks; } fx_scenario_t;\n`;
s += `#define FX_TOLERANCE ${fx.tolerance}\n`;
fx.scenarios.forEach((sc, i) => {
  s += `static const fx_tick_t fx_s${i}[] = {\n`;
  for (const { input: a, output: o } of sc.ticks) {
    const ev = o.events.reduce((m, e) => m | EV[e], 0);
    s += ` {${n(a.t)},${n(a.q[0])},${n(a.q[1])},${n(a.q[2])},${n(a.q[3])},${n(a.h)},${a.button ? 1 : 0},${n(a.droneAlt)},${MODES[o.mode]},${n(o.roll)},${n(o.pitch)},${n(o.yaw)},${n(o.climb)},${n(o.targetAlt)},${ev}},\n`;
  }
  s += `};\n`;
});
s += `static const fx_scenario_t fx_scenarios[] = {\n`;
fx.scenarios.forEach((sc, i) => (s += ` {"${sc.name}", ${sc.ticks.length}, fx_s${i}},\n`));
s += `};\n#define FX_COUNT ${fx.scenarios.length}\n`;
writeFileSync(out, s);
