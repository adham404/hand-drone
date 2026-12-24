// node --test tests/*.test.ts
// Synthetic hands in camera coordinates -> the orientation and mapping result the spec asks for.
import { test } from "node:test";
import assert from "node:assert/strict";
import { DEFAULT_IMU_OPTIONS, VirtualImu, handQuat, metresPerImageHeight, type HandFrame, type Handedness, type Landmark } from "../lib/input/virtualImu.ts";
import { handUpDot, initialState, qConj, qMul, qToEuler, step, type Quat } from "../lib/control/mapping.ts";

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
  put(13, 0.08, -0.022 * thumbSide);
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

// ---- the camera filter -------------------------------------------------------------------------------------------

let seed = 9;
const uniform = () => { // mulberry32
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};
const gauss = () => Math.sqrt(-2 * Math.log(uniform() + 1e-12)) * Math.cos(2 * Math.PI * uniform());

/** One 30 fps camera result for a hand at `dist` metres from a 45-degree-tall webcam view, wrist raised by `lift`. */
function frame(time: number, o: { pitch?: number; lift?: number; dist?: number; noise?: number; side?: Handedness; label?: Handedness } = {}): HandFrame {
  const { pitch = 0, lift = 0, dist = 0.55, noise = 0, side = "Right" } = o;
  const view = 2 * dist * Math.tan(22.5 / D), aspect = 4 / 3;
  const world = hand(side, pitch), used = [0, 5, 9, 13, 17];
  const all = world.map((p, i) => (used.includes(i) ? p : world[used[i % 5]])); // no idle zeros: they would count as a size
  return {
    time, aspect, label: o.label ?? side, score: 0.95,
    world: all.map((p) => ({ x: p.x + noise * 0.003 * gauss(), y: p.y + noise * 0.003 * gauss(), z: p.z + noise * 0.008 * gauss() })),
    image: all.map((p) => ({ x: 0.5 + p.x / view / aspect, y: 0.5 + (p.y - lift) / view, z: 0 })),
  };
}
const feed = (imu: VirtualImu, from: number, secs: number, o: (t: number) => Parameters<typeof frame>[1]) => {
  for (let i = 1; i <= Math.round(secs * 30); i++) imu.update(from + i / 30, frame(from + i / 30, o(i / 30)));
};
const pitchOf = (q: Quat) => qToEuler(q).pitch * D;
const newImu = () => new VirtualImu({ ...DEFAULT_IMU_OPTIONS });

test("tilting the hand does not change its height", () => {
  const imu = newImu();
  feed(imu, 0, 1, () => ({}));
  const h = imu.h;
  feed(imu, 1, 1, () => ({ pitch: 25 }));
  assert.ok(Math.abs(imu.h - h) < 0.002, `moved ${imu.h - h} m`);
});

test("a 10 cm lift reads 10 cm near and far from the camera", () => {
  for (const dist of [0.35, 0.55, 0.8]) {
    const f = frame(0, { dist });
    assert.ok(Math.abs(metresPerImageHeight(f.world, f.image, f.aspect)! / (2 * dist * Math.tan(22.5 / D)) - 1) < 1e-6);
    const imu = newImu();
    feed(imu, 0, 1, () => ({ dist }));
    const h = imu.h;
    feed(imu, 1, 1.5, (t) => ({ dist, lift: 0.1 * Math.min(1, t / 0.5) }));
    assert.ok(Math.abs(imu.h - h - 0.1) < 0.005, `${dist} m away: ${imu.h - h}`);
  }
});

test("a still hand is steady under tracking noise, and a quick tilt gets through", () => {
  const imu = newImu(), seen: number[] = [];
  let worst = 0;
  for (let i = 1; i <= 900; i++) {
    imu.update(i / 30, frame(i / 30, { noise: 1 }));
    if (i > 60) { seen.push(pitchOf(imu.q)); worst = Math.max(worst, Math.abs(pitchOf(imu.q))); }
  }
  const mean = seen.reduce((a, b) => a + b) / seen.length;
  const sd = Math.sqrt(seen.reduce((a, b) => a + (b - mean) ** 2, 0) / seen.length);
  assert.ok(sd < 1.1, `sd ${sd} deg`);
  assert.ok(worst < 5, `worst ${worst} deg: inside the 8 degree deadzone`);

  const quick = newImu();
  feed(quick, 0, 1, () => ({}));
  feed(quick, 1, 0.4, (t) => ({ pitch: 25 * Math.min(1, t / 0.3) }));
  assert.ok(pitchOf(quick.q) > 22.5, `0.1 s after a 25 degree tilt: ${pitchOf(quick.q)}`);
});

test("the hand is recognised by itself, and one wrong guess does not flip it", () => {
  for (const side of ["Right", "Left"] as const) {
    const imu = newImu();
    feed(imu, 0, 0.5, () => ({ side }));
    assert.equal(imu.hand, side);
    assert.ok(handUpDot(imu.q) > 0.95, "palm down");
    const other = side === "Right" ? "Left" : "Right";
    imu.update(0.54, frame(0.54, { side, label: other }));
    assert.equal(imu.hand, side);
    // a first guess that was wrong is corrected
    const late = newImu();
    late.update(0.03, frame(0.03, { side, label: other }));
    feed(late, 0.04, 0.5, () => ({ side }));
    assert.equal(late.hand, side);
    // but never while the drone is following the hand
    const flying = newImu();
    feed(flying, 0, 0.5, () => ({ side }));
    for (let i = 1; i < 60; i++) flying.update(1, frame(0.5 + i / 30, { side, label: other }), true);
    assert.equal(flying.hand, side);
  }
});

test("a lost hand pauses, and coming back elsewhere does not jump the height", () => {
  const imu = newImu();
  feed(imu, 0, 1, () => ({ lift: 0.1 }));
  const h = imu.h;
  assert.equal(imu.read(1.1).present, true);
  assert.equal(imu.read(1.5).present, false);
  assert.ok(handUpDot(imu.read(1.5).q) < -0.9);
  imu.update(2, frame(2, { lift: -0.1 }));
  assert.ok(Math.abs(imu.h - h) < 1e-9);
  const rel = qMul(qConj(handQuat(frame(2).world, "Right")), imu.q);
  assert.ok(Math.abs(pitchOf(rel)) < 1e-6, "orientation restarts from what is seen now");
});
