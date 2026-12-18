import { test } from "node:test";
import assert from "node:assert/strict";
import { applyEvents, newDrone, stepFlight } from "../lib/sim/flight.ts";
import { initialState, qFromEuler, step, type MappingOutput, type Quat } from "../lib/control/mapping.ts";

const PALM_UP: Quat = [0, 1, 0, 0];
const D = Math.PI / 180;

/** Run hand input through the mapping and the flight model at 100 Hz. */
function fly(script: { q: Quat; secs: number; button?: boolean; h?: number }[]) {
  const d = newDrone();
  let s = initialState();
  let t = 0;
  let out: MappingOutput | null = null;
  for (const seg of script) {
    for (let i = 0; i < seg.secs * 100; i++) {
      const r = step(s, { t, q: seg.q, h: seg.h ?? 0, button: !!seg.button, droneAlt: d.pos[2] });
      s = r.state;
      out = r.output;
      applyEvents(d, out.events);
      stepFlight(d, out, 0.01);
      t += 0.01;
    }
  }
  return { d, out: out! };
}

test("take off climbs to about 1 m and holds", () => {
  const { d } = fly([{ q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 4 }]);
  assert.ok(Math.abs(d.pos[2] - 1.0) < 0.05, `alt ${d.pos[2]}`);
  assert.ok(d.armed);
});

test("tilting the hand forward flies forward (+y), then palm up stops it", () => {
  const level = qFromEuler(0, 0, 0);
  const { d } = fly([
    { q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 2 },
    { q: level, secs: 0.5 }, { q: qFromEuler(0, 25 * D, 0), secs: 2 },
  ]);
  assert.ok(d.pos[1] > 1.0, `y ${d.pos[1]}`);
  assert.ok(Math.abs(d.pos[0]) < 0.05, `x ${d.pos[0]}`);
  assert.ok(d.pitch > 0, "nose tilted forward while accelerating/at speed");
  const r2 = fly([
    { q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 2 },
    { q: level, secs: 0.5 }, { q: qFromEuler(0, 25 * D, 0), secs: 2 }, { q: PALM_UP, secs: 3 },
  ]);
  assert.ok(Math.hypot(r2.d.vel[0], r2.d.vel[1]) < 0.05, "stopped after the pause");
});

test("raising the hand 10 cm climbs to 1.5 m", () => {
  const level = qFromEuler(0, 0, 0);
  const { d } = fly([
    { q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 3 },
    { q: level, secs: 0.5, h: 0 }, { q: level, secs: 4, h: 0.1 },
  ]);
  assert.ok(Math.abs(d.pos[2] - 1.5) < 0.05, `alt ${d.pos[2]}`);
});

test("land comes down and disarms; emergency stop falls", () => {
  const { d } = fly([{ q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 3 },
    { q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 4 }]);
  assert.equal(d.pos[2], 0);
  assert.equal(d.armed, false);
  const r = fly([{ q: PALM_UP, secs: 1.05, button: true }, { q: PALM_UP, secs: 3 },
    { q: PALM_UP, secs: 0.1, button: true }, { q: PALM_UP, secs: 0.1 }, { q: PALM_UP, secs: 0.1, button: true },
    { q: PALM_UP, secs: 1 }]);
  assert.equal(r.d.armed, false);
  assert.equal(r.d.pos[2], 0);
});
