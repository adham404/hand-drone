// node --test tests/*.test.ts
// Synthetic hands in camera coordinates -> the orientation and mapping result the spec asks for.
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { DEFAULT_IMU_OPTIONS, VirtualImu, type HandFrame, type Handedness, type Landmark } from "../lib/input/virtualImu.ts";
import { FOCAL, palmPose } from "../lib/input/palmPose.ts";
import { handUpDot, initialState, qConj, qFromEuler, qMul, qToEuler, step, type Quat } from "../lib/control/mapping.ts";
import { Engine } from "../lib/engine.ts";
import { initPhysics } from "../lib/sim/flight.ts";

await initPhysics();

const D = 180 / Math.PI, ASPECT = 4 / 3;

interface Pose { pitch?: number; roll?: number; yaw?: number; lift?: number; dist?: number; pivot?: number; low?: number; size?: number }

/** What a 45-degree webcam sees of a hand pointing at it, palm down, then turned (degrees). Its proportions differ a
 * little from the solver's own palm, as a real hand's do. */
function picture(side: Handedness, { pitch = 0, roll = 0, yaw = 0, lift = 0, dist = 0.55, low = 0.08, size = 1, pivot = 0 }: Pose = {}): Landmark[] {
  const palm: Record<number, [number, number, number]> = {
    0: [0, 0, 0], 1: [0.028, 0.024, -0.01], 5: [0.092, 0.025, -0.002], 9: [0.092, 0.002, 0], 13: [0.086, -0.018, -0.002], 17: [0.074, -0.036, -0.008],
  };
  const q = qFromEuler(yaw / D, pitch / D, roll / D), thumb = side === "Right" ? 1 : -1;
  return Array.from({ length: 21 }, (_, i) => {
    const [x, y, z] = (palm[i] ?? palm[9]).map((v) => v * size);
    const [, rx, wy, wz] = qMul(qMul(q, [0, x - pivot, y * thumb, z]), qConj(q)), wx = rx + pivot;
    const depth = dist - wx;
    return { x: 0.5 + (FOCAL * wy) / depth / ASPECT, y: 0.5 - (FOCAL * (wz - low + lift)) / depth, z: 0 };
  });
}
const euler = (q: Quat) => { const e = qToEuler(q); return { pitch: e.pitch * D, roll: e.roll * D, yaw: e.yaw * D }; };
const near = (got: number, want: number, tol: number, what: string) => assert.ok(Math.abs(got - want) <= tol, `${what}: ${got.toFixed(1)}, expected ${want} +- ${tol}`);

test("each turn of the palm is read from the picture alone, on either hand", () => {
  for (const side of ["Right", "Left"] as const)
    for (const pose of [{}, { pitch: 25 }, { pitch: -25 }, { roll: 25 }, { roll: -25 }, { yaw: 30 }, { yaw: -30 }] as Pose[]) {
      const level = palmPose(picture(side), ASPECT, side, null);
      let p = level;
      for (let k = 1; k <= 6; k++) p = palmPose(picture(side, Object.fromEntries(Object.entries(pose).map(([a, v]) => [a, (v * k) / 6]))), ASPECT, side, p);
      const e = euler(qMul(qConj(level.q), p.q));
      for (const a of ["pitch", "roll", "yaw"] as const) near(e[a], pose[a] ?? 0, 4, `${side} ${JSON.stringify(pose)} ${a}`);
    }
});

// Real MediaPipe output for a rendered 3D hand at known angles. Its own depth had a forward tilt reading as backward.
interface Tracked { pose: Pose; label: Handedness; image: [number, number][] }
const tracked: Tracked[] = JSON.parse(readFileSync(new URL("./tracked-hand.json", import.meta.url), "utf8"));

test("real tracker output: every tilt and twist reads in its own direction, and mostly on its own axis", () => {
  const points = (t: Tracked) => t.image.map(([x, y]) => ({ x, y }));
  const level = palmPose(points(tracked[0]), ASPECT, "Right", null);
  for (const t of tracked.slice(1)) {
    const e = euler(qMul(qConj(level.q), palmPose(points(t), ASPECT, "Right", level).q));
    for (const a of ["pitch", "roll", "yaw"] as const) near(e[a], t.pose[a] ?? 0, t.pose[a] ? 10 : 16, `${JSON.stringify(t.pose)} ${a}`);
  }
});

test("palm up -> the mapping's palm-up test passes", () => {
  const { q } = palmPose(picture("Right", { roll: 180 }), ASPECT, "Right", null);
  assert.ok(handUpDot(q) < -0.8, `up ${handUpDot(q)}`);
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
  const see = (p?: Pose) => palmPose(picture("Right", p), ASPECT, "Right", null).q;
  run(see({ roll: 180 }), 1.1, true); // hold the button: take off
  run(see(), 0.5); // palm down: engage
  const out = run(see({ pitch: 25 }), 0.2);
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

/** One 30 fps camera result; noise 1 is about 2 px of 480 on every point. */
function frame(time: number, o: Pose & { noise?: number; side?: Handedness; label?: Handedness } = {}): HandFrame {
  const { noise = 0, side = "Right" } = o, px = (noise * 2) / 480;
  return {
    time, aspect: ASPECT, label: o.label ?? side, score: 0.95,
    image: picture(side, o).map((p) => ({ x: p.x + (px * gauss()) / ASPECT, y: p.y + px * gauss(), z: 0 })),
  };
}
const feed = (imu: VirtualImu, from: number, secs: number, o: (t: number) => Parameters<typeof frame>[1]) => {
  for (let i = 1; i <= Math.round(secs * 30); i++) imu.update(from + i / 30, frame(from + i / 30, o(i / 30)));
};
const pitchOf = (q: Quat) => qToEuler(q).pitch * D;
const newImu = () => new VirtualImu({ ...DEFAULT_IMU_OPTIONS });

test("tilting the hand about its knuckles does not change its height", () => {
  const imu = newImu();
  feed(imu, 0, 1, () => ({ pivot: 0.086 }));
  const h = imu.h;
  feed(imu, 1, 1, () => ({ pitch: 25, pivot: 0.086 }));
  assert.ok(Math.abs(imu.h - h) < 0.005, `moved ${imu.h - h} m`);
});

test("a 10 cm lift reads 10 cm near and far from the camera", () => {
  for (const dist of [0.35, 0.55, 0.8]) {
    const imu = newImu();
    feed(imu, 0, 1, () => ({ dist }));
    const h = imu.h;
    feed(imu, 1, 1.5, (t) => ({ dist, lift: 0.1 * Math.min(1, t / 0.5) }));
    assert.ok(Math.abs(imu.h - h - 0.1) < 0.012, `${dist} m away: ${imu.h - h}`);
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
  assert.equal(imu.read(1.6).present, false);
  assert.ok(handUpDot(imu.read(1.6).q) < -0.9);
  imu.update(2, frame(2, { lift: -0.1 }));
  assert.ok(Math.abs(imu.h - h) < 1e-9);
  near(pitchOf(imu.q), 0, 4, "orientation restarts from what is seen now");
});

test("a frame with nonsense points is skipped, not flown", () => {
  const imu = newImu();
  feed(imu, 0, 1, () => ({}));
  const before = pitchOf(imu.q), bad = frame(1.03);
  bad.image = bad.image.map((_, i) => ({ x: (i * 0.37) % 1, y: (i * 0.61) % 1, z: 0 }));
  imu.update(1.03, bad);
  near(pitchOf(imu.q), before, 1e-9, "pitch after the bad frame");
  feed(imu, 1.03, 0.3, () => ({}));
  near(pitchOf(imu.q), before, 1, "pitch once the hand is back");
});

test("says which way to move a hand the camera cannot read well", () => {
  const imu = newImu();
  imu.update(0, frame(0));
  assert.equal(imu.leaving, null);
  imu.update(0.03, frame(0.03, { low: 0.2 }));
  assert.equal(imu.leaving, "bottom");
  imu.update(0.06, frame(0.06, { low: 0.01 }));
  assert.equal(imu.leaving, "top");
});

test("a frame misread as palm up neither pauses the drone nor sticks", () => {
  const imu = newImu();
  feed(imu, 0, 1, () => ({}));
  imu.update(1.03, frame(1.03, { roll: 180 }));
  assert.ok(handUpDot(imu.q) > 0.95, "one frame is ignored");
  // even a wrong pose already being followed is dropped once the picture says otherwise
  const up = palmPose(picture("Right", { roll: 180 }), ASPECT, "Right", null);
  assert.ok(handUpDot(palmPose(picture("Right"), ASPECT, "Right", up).q) > 0.95);
  // a real turn to palm up still gets through quickly
  feed(imu, 1.03, 0.4, (t) => ({ roll: Math.min(180, 900 * t) }));
  assert.ok(handUpDot(imu.q) < -0.8, `up ${handUpDot(imu.q)}`);
});

// How a real hand rests in front of a laptop: fingers pointing 25 degrees inwards and 40 up, leaning a little.
const REST: Quat = qFromEuler(25 / D, -40 / D, -10 / D);

/** Flies a hand that takes control in the REST pose, then turns by `turn` (degrees) about the screen's axes. */
function flyFromRest(turn: { pitch?: number; roll?: number; yaw?: number }, drop = 0) {
  const e = new Engine();
  e.source = "camera";
  let t = 0;
  const go = (secs: number, k: (s: number) => number) => {
    for (let i = 1; i <= secs * 30; i++) {
      t += 1 / 30;
      const a = k(i / 30), at = qFromEuler(((turn.yaw ?? 0) * a) / D, ((turn.pitch ?? 0) * a) / D, ((turn.roll ?? 0) * a) / D);
      const p = qToEuler(qMul(at, REST));
      e.imu.update(e.t, frame(t, { pitch: p.pitch * D, roll: p.roll * D, yaw: p.yaw * D, lift: -drop * a }), e.out.mode === "ENGAGED");
      e.advance(1 / 30);
    }
    return { ...e.out };
  };
  e.button = true;
  go(1.2, () => 0);
  e.button = false;
  const level = go(1.5, () => 0), tilted = go(1.2, (s) => Math.min(1, s / 0.3)), back = go(1.5, (s) => Math.max(0, 1 - s / 0.3));
  return { level, tilted, back };
}

test("a hand resting inwards and upwards still flies straight: each tilt moves the drone on its own axis only", () => {
  for (const [turn, axis, sign] of [[{ pitch: 35 }, "pitch", 1], [{ pitch: -30 }, "pitch", -1], [{ roll: 35 }, "roll", 1], [{ roll: -35 }, "roll", -1], [{ yaw: 35 }, "yaw", -1]] as const) {
    const { level, tilted, back } = flyFromRest(turn);
    assert.equal(level.mode, "ENGAGED");
    for (const a of ["pitch", "roll", "yaw"] as const) {
      assert.equal(level[a], 0, `level ${a}`);
      if (a === axis) assert.ok(sign * tilted[a] > 0.35, `${JSON.stringify(turn)} ${a} ${tilted[a]}`);
      else near(tilted[a], 0, 0.08, `${JSON.stringify(turn)} ${a}`);
      near(back[a], 0, 0.01, `levelled ${a}`);
    }
  }
});

test("a tilt that drops the arm 5 cm barely moves the drone, and levelling restores the height", () => {
  const { level, tilted, back } = flyFromRest({ pitch: -35 }, 0.05);
  near(tilted.targetAlt, level.targetAlt, 0.15, "height while tilted");
  near(back.targetAlt, level.targetAlt, 0.05, "height after");
});
