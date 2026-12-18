// node --test tests/*.test.ts
// Synthetic hands in camera coordinates -> the orientation and mapping result the spec asks for.
import { test } from "node:test";
import assert from "node:assert/strict";
import { handQuat, type Landmark } from "../lib/input/virtualImu.ts";
import { handUpDot, initialState, qToEuler, step, type Quat } from "../lib/control/mapping.ts";

const D = 180 / Math.PI;

/** A hand in the camera frame: the user faces the camera with fingers pointing at it, palm down. Rotate it by
 * pitchDeg (fingers down) about the hand's own left axis. */
function hand(side: "Right" | "Left", pitchDeg = 0, palmUp = false): Landmark[] {
  const lm: Landmark[] = Array.from({ length: 21 }, () => ({ x: 0, y: 0, z: 0 }));
  const c = Math.cos(pitchDeg / D), s = Math.sin(pitchDeg / D);
  // world-frame points (x forward, y left, z up) -> camera (x = wy, y = -wz, z = -wx)
  const put = (i: number, fwd: number, left: number) => {
    const flip = palmUp ? -1 : 1; // palm up: turned 180 degrees about the fingers' axis
    const wx = fwd * c, wy = left * flip, wz = -fwd * s * flip;
    lm[i] = { x: wy, y: -wz, z: -wx };
  };
  const thumbSide = side === "Right" ? 1 : -1; // right hand palm down: index finger on the left
  put(0, 0, 0);
  put(9, 0.09, 0);
  put(5, 0.085, 0.022 * thumbSide);
  put(17, 0.075, -0.03 * thumbSide);
  return lm;
}

test("right hand palm down, fingers forward -> identity", () => {
  const q = handQuat(hand("Right"), "Right");
  assert.ok(Math.abs(Math.abs(q[0]) - 1) < 1e-9, `q = ${q}`);
});

test("left hand palm down -> identity too", () => {
  const q = handQuat(hand("Left"), "Left");
  assert.ok(Math.abs(Math.abs(q[0]) - 1) < 1e-9, `q = ${q}`);
});

test("fingers tilted down 20 degrees -> pitch +20 (forward)", () => {
  const e = qToEuler(handQuat(hand("Right", 20), "Right"));
  assert.ok(Math.abs(e.pitch * D - 20) < 1e-6, `pitch ${e.pitch * D}`);
});

test("palm up -> the mapping's palm-up test passes", () => {
  const q = handQuat(hand("Right", 0, true), "Right");
  assert.ok(handUpDot(q) < -0.9, `up ${handUpDot(q)}`);
});

test("camera hand drives the mapping: engage, then tilt forward flies forward", () => {
  let s = initialState();
  const run = (q: Quat, secs: number, button = false) => {
    let out;
    for (let i = 0; i < secs * 100; i++) {
      const r = step(s, { t: tick++ / 100, q, h: 0, button, droneAlt: 1 });
      s = r.state;
      out = r.output;
    }
    return out!;
  };
  let tick = 0;
  run(handQuat(hand("Right", 0, true), "Right"), 1.1, true); // hold the button: take off
  run(handQuat(hand("Right"), "Right"), 0.5); // palm down: engage
  const out = run(handQuat(hand("Right", 25), "Right"), 0.2);
  assert.equal(out.mode, "ENGAGED");
  assert.ok(out.pitch > 0.3, `pitch ${out.pitch}`);
});
