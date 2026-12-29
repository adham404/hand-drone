// The band over USB: a double press while landed learns which way is forward.
import { test } from "node:test";
import assert from "node:assert/strict";
import { Engine, type Source } from "../lib/engine.ts";
import { qConj, qFromEuler, qMul, type Quat } from "../lib/control/mapping.ts";
import { initPhysics } from "../lib/sim/flight.ts";

await initPhysics();

const D = Math.PI / 180;
const REST = qFromEuler(25 * D, -30 * D, -10 * D); // a right hand at rest: inwards, fingers raised
/** The resting hand turned about the user's own axes. */
const turned = (pitch: number, roll = 0): Quat => qMul(qFromEuler(0, pitch * D, roll * D), REST);

function rig(source: Source = "band") {
  const e = new Engine(), seen: string[] = [];
  e.source = source;
  e.onEvent = (ev) => seen.push(ev);
  const hold = (secs: number, q: Quat, button = false) => {
    for (let i = 0; i < secs * 100; i++) {
      e.button = button;
      e.bandSample({ q, h: 0, button, battMv: 4000, seq: 0 });
      e.advance(0.0100001);
    }
  };
  const doublePress = () => { hold(0.1, REST, true); hold(0.15, REST); hold(0.1, REST, true); };
  const fly = () => { hold(1.1, REST, true); hold(3, REST); };
  return { e, seen, hold, doublePress, fly };
}

test("after the setup, tilting ahead flies straight ahead and tilting right flies right", () => {
  const { e, seen, hold, doublePress, fly } = rig();
  doublePress(); hold(0.6, REST); hold(0.8, turned(32)); hold(0.3, REST);
  assert.deepEqual(seen, ["setup", "setupReady", "setupDone"]);
  assert.ok(Math.abs(e.bandForward / D + 25) < 2, `forward ${e.bandForward / D}`);
  fly();
  assert.equal(e.out.mode, "ENGAGED");
  hold(0.3, turned(30));
  assert.ok(e.out.pitch > 0.6 && e.out.roll === 0 && e.out.yaw === 0, JSON.stringify(e.out));
  hold(0.3, turned(0, 30));
  assert.ok(e.out.roll > 0.6 && e.out.pitch === 0 && e.out.yaw === 0, JSON.stringify(e.out));
});

test("in the air a double press is still the emergency stop, and starts no setup", () => {
  const { e, seen, doublePress, fly } = rig();
  fly(); doublePress();
  assert.equal(e.out.mode, "LANDED");
  assert.deepEqual(seen, ["takeoff", "engage", "disarm"]);
  assert.equal(e.map.setup, null);
});

test("the camera and keyboard have no setup", () => {
  for (const s of ["camera", "keyboard"] as const) {
    const { seen, doublePress } = rig(s);
    doublePress();
    assert.deepEqual(seen, []);
  }
});
