// The physics against what physics says, and the whole chain from hand to drone.
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { DEFAULT_FLIGHT, FlightSim, G, MASS, initPhysics, type FlightParams } from "../lib/sim/flight.ts";
import { ROOM } from "../lib/sim/world.ts";
import { Engine } from "../lib/engine.ts";
import { initialState, qFromEuler, step, type MappingOutput, type Quat } from "../lib/control/mapping.ts";

await initPhysics();
const PALM_UP: Quat = [0, 1, 0, 0], LEVEL = qFromEuler(0, 0, 0);
const D = Math.PI / 180;
const near = (a: number, b: number, tol: number, what: string) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a}, expected ${b} +- ${tol}`);
const body = JSON.parse(readFileSync(new URL("../lib/sim/drone-body.json", import.meta.url), "utf8"));

/** Hand input through the mapping and the physics at 100 Hz. */
function fly(script: { q: Quat; secs: number; button?: boolean; h?: number }[], p: FlightParams = DEFAULT_FLIGHT, sim = new FlightSim(5)) {
  let s = initialState(), t = 0;
  let out: MappingOutput | null = null;
  for (const seg of script) for (let i = 0; i < seg.secs * 100; i++) {
    const r = step(s, { t, q: seg.q, h: seg.h ?? 0, button: !!seg.button, droneAlt: sim.drone.pos[2] });
    s = r.state;
    out = r.output;
    sim.events(out.events);
    sim.step(out, 0.01, p);
    t += 0.01;
  }
  return { d: sim.drone, out: out!, sim };
}
const TAKEOFF = { q: PALM_UP, secs: 1.05, button: true };
const wind = (speed: number, gust = 0): FlightParams => ({ ...DEFAULT_FLIGHT, wind: { speed, toward: 90, gust } });
const idle = { mode: "LANDED", roll: 0, pitch: 0, yaw: 0, climb: 0, targetAlt: 0, events: [] } as MappingOutput;

// ---- the body

test("the drone weighs what the parts list says, balances in the middle and has a plausible inertia", () => {
  near(MASS, 0.198, 0.002, "mass kg (spec/budgets.md)");
  near(Math.hypot(body.com[0], body.com[1]), 0, 0.0005, "centre of mass off centre");
  // between a point in the middle and all of it out at the duct edge
  for (const i of body.inertia) assert.ok(i > MASS * 0.02 ** 2 && i < MASS * 0.08 ** 2, `inertia ${i}`);
  assert.ok(body.inertia[2] < body.inertia[0] + body.inertia[1], "a real body's moments obey the triangle rule");
});

test("Rapier turns the body with exactly the CAD's inertia", () => {
  for (const axis of [0, 1, 2]) {
    const s = new FlightSim(1);
    s.body.setTranslation({ x: 0, y: 0, z: 1.5 }, true);
    const v = [0, 0, 0].map((_, i) => (i === axis ? 1e-4 : 0));
    s.body.applyTorqueImpulse({ x: v[0], y: v[1], z: v[2] }, true);
    const w = s.body.angvel();
    near([w.x, w.y, w.z][axis] / (1e-4 / body.inertia[axis]), 1, 0.01, `axis ${axis}`);
  }
});

// ---- gravity and air

test("with the motors off it falls under gravity, held back by the air just as the equations say", () => {
  const s = new FlightSim(1);
  s.body.setTranslation({ x: 0, y: 0, z: 2.5 }, true);
  s.step(idle, 0.5);
  // falling with drag has an exact solution: v = vt tanh(g t / vt), with vt the terminal speed
  const vt = Math.sqrt((2 * MASS * G) / (1.225 * 1.1 * 0.4 * body.frame[0] * body.frame[1])), t = 0.5;
  near(s.drone.vel[2], -vt * Math.tanh((G * t) / vt), 0.02, "speed after 0.5 s");
  near(s.drone.pos[2], 2.5 - 0.006 - (vt * vt / G) * Math.log(Math.cosh((G * t) / vt)), 0.01, "height after 0.5 s");
});

test("hovering takes a thrust equal to the weight, at the budget's current", () => {
  const { d } = fly([TAKEOFF, { q: PALM_UP, secs: 5 }]);
  near(d.pos[2], 1, 0.03, "height");
  near(d.thrust.reduce((a, b) => a + b), MASS * G, 0.02, "thrust N");
  assert.ok(d.amps > 3.8 && d.amps < 4.7, `${d.amps} A (spec/budgets.md: 3.8 to 4.4 A + electronics)`);
});

test("a heavier load needs more thrust and drains the battery faster", () => {
  const load = fly([TAKEOFF, { q: PALM_UP, secs: 6 }], { ...DEFAULT_FLIGHT, payload: 0.1 }), empty = fly([TAKEOFF, { q: PALM_UP, secs: 6 }]);
  near(load.d.thrust.reduce((a, b) => a + b), (MASS + 0.1) * G, 0.03, "thrust N");
  near(load.d.amps / empty.d.amps, ((MASS + 0.1) / MASS) ** 1.5, 0.12, "current goes with thrust to the 3/2");
  near(load.d.pos[2], 1, 0.03, "height");
});

test("it leans into a steady wind just enough to balance the drag, and stays put", () => {
  const lean: number[] = [];
  for (const v of [2, 4]) {
    const { d } = fly([TAKEOFF, { q: PALM_UP, secs: 14 }], wind(v));
    near(Math.hypot(d.pos[0], d.pos[1]), 0, 0.05, `${v} m/s: place`);
    near(Math.hypot(...d.vel), 0, 0.03, `${v} m/s: speed`);
    assert.ok(d.roll < -2 * D && Math.abs(d.pitch) < 1 * D, "leans left into a wind blowing right");
    // force balance: sideways thrust = drag, upward = weight, so tan(lean) = drag / weight
    const t = d.thrust.reduce((a, b) => a + b);
    near(t * Math.cos(d.roll), MASS * G, 0.08, "vertical balance N");
    lean.push(Math.tan(-d.roll));
  }
  assert.ok(lean[1] > 1.8 * lean[0], `twice the wind, at least about twice the lean: ${lean}`);
});

test("a wind beyond its lean limit carries it off", () => {
  const { d } = fly([TAKEOFF, { q: PALM_UP, secs: 5 }], wind(11));
  assert.ok(d.pos[0] > 2.5, `x ${d.pos[0]}`);
});

test("gusts push it about but it holds its place", () => {
  const sim = new FlightSim(7), p = wind(3, 0.4);
  fly([TAKEOFF, { q: PALM_UP, secs: 6 }], p, sim);
  let far = 0, moved = 0;
  for (let i = 0; i < 1500; i++) {
    sim.step({ ...idle, mode: "PAUSED", climb: 1 - sim.drone.pos[2] }, 0.01, p);
    far = Math.max(far, Math.hypot(sim.drone.pos[0], sim.drone.pos[1]));
    moved = Math.max(moved, Math.hypot(...sim.drone.vel));
  }
  assert.ok(far < 0.8 && moved > 0.03, `strays ${far} m, up to ${moved} m/s`);
});

// ---- contact

test("it stands still on its feet, and a dropped drone comes to rest on the floor", () => {
  const s = new FlightSim(1);
  s.step(idle, 3);
  near(Math.hypot(...s.drone.pos), 0, 0.002, "stays on the pad");
  assert.ok(s.drone.touching);
  s.body.setTranslation({ x: 0.3, y: -1, z: 2.8 }, true);
  s.step(idle, 4);
  near(Math.hypot(...s.drone.vel), 0, 0.02, "at rest");
  near(s.drone.pos[2], 0, 0.06, "on the floor");
});

test("walls, floor and ceiling hold at full speed", () => {
  const s = new FlightSim(1);
  for (const v of [[12, 0, 0], [0, -12, 0], [0, 0, 12], [6, 6, -12]] as const) {
    s.body.setTranslation({ x: 0, y: 0, z: 1.5 }, true);
    s.body.setLinvel({ x: v[0], y: v[1], z: v[2] }, true);
    for (let i = 0; i < 100; i++) {
      s.step(idle, 0.01);
      const [x, y, z] = s.drone.pos;
      assert.ok(Math.abs(x) < ROOM[0] && Math.abs(y) < ROOM[1] && z > -0.02 && z < ROOM[2], `escaped at ${s.drone.pos}`);
    }
  }
});

test("a hoop is solid at the rim and open in the middle", () => {
  const through = new FlightSim(1), rim = new FlightSim(1);
  for (const [s, z] of [[through, 1.0], [rim, 1.35]] as const) {
    s.body.setTranslation({ x: 0, y: 1.2, z }, true);
    s.body.setLinvel({ x: 0, y: 5, z: 0.8 }, true);
    s.step(idle, 0.35);
  }
  assert.ok(through.drone.pos[1] > 2.6, `through the middle: y ${through.drone.pos[1]}`);
  assert.ok(rim.drone.pos[1] < 2.3, `stopped by the rim: y ${rim.drone.pos[1]}`);
});

test("boxes stand by themselves, and a strong wind shifts the light ones", () => {
  const calm = new FlightSim(1), windy = new FlightSim(1), start = calm.boxes.map((b) => b.pos);
  calm.step(idle, 4);
  calm.boxes.forEach((b, i) => near(Math.hypot(...b.pos.map((v, k) => v - start[i][k])), 0, 0.01, `box ${i}`));
  windy.step(idle, 4, wind(9));
  assert.ok(windy.boxes[2].pos[0] - start[2][0] > 0.1, "9 m/s slides the 180 g box");
});

// ---- the flight controller, through the hand

test("tilting the hand forward leans the nose down and flies forward; palm up stops it", () => {
  const script = [TAKEOFF, { q: PALM_UP, secs: 3 }, { q: LEVEL, secs: 0.5 }, { q: qFromEuler(0, 25 * D, 0), secs: 1 }];
  const a = fly(script).d;
  assert.ok(a.pos[1] > 0.4 && a.vel[1] > 0.8, `y ${a.pos[1]}, ${a.vel[1]} m/s`);
  near(a.pos[0], 0, 0.05, "sideways");
  const early = fly([...script.slice(0, 3), { ...script[3], secs: 0.5 }]).d;
  assert.ok(early.pitch > 8 * D, `nose down to speed up: ${early.pitch / D}`);
  const b = fly([...script, { q: PALM_UP, secs: 4 }]).d;
  near(Math.hypot(b.vel[0], b.vel[1]), 0, 0.06, "stopped");
});

test("full stick reaches the speed limit and no more", () => {
  const s = new FlightSim(1);
  s.events(["takeoff"]);
  s.step({ ...idle, mode: "PAUSED", climb: 0.5 }, 1.5);
  s.body.setTranslation({ x: 0, y: -3.5, z: 1.8 }, true);
  let top = 0;
  for (let i = 0; i < 220; i++) { s.step({ ...idle, mode: "ENGAGED", pitch: 1 }, 0.01); top = Math.max(top, s.drone.vel[1]); }
  near(top, 2.5, 0.25, "m/s");
});

test("raising the hand 10 cm climbs to 1.5 m; a twist turns it the same way", () => {
  const { d } = fly([TAKEOFF, { q: PALM_UP, secs: 4 }, { q: LEVEL, secs: 0.5 }, { q: LEVEL, secs: 5, h: 0.1 }]);
  near(d.pos[2], 1.5, 0.05, "height");
  const t = fly([TAKEOFF, { q: PALM_UP, secs: 4 }, { q: LEVEL, secs: 0.5 }, { q: qFromEuler(-45 * D, 0, 0), secs: 1 }]).d;
  assert.ok(t.yaw < -60 * D, `clockwise: ${t.yaw / D}`);
});

test("land comes down gently and stops the motors; the emergency stop drops it", () => {
  const { d, sim } = fly([TAKEOFF, { q: PALM_UP, secs: 3 }, TAKEOFF, { q: PALM_UP, secs: 5 }]);
  near(d.pos[2], 0, 0.005, "on the floor");
  assert.equal(d.armed, false);
  assert.deepEqual(sim.notices, ["landed"]);
  const r = fly([TAKEOFF, { q: PALM_UP, secs: 3 }, { q: PALM_UP, secs: 0.1, button: true }, { q: PALM_UP, secs: 0.1 }, { q: PALM_UP, secs: 0.1, button: true }, { q: PALM_UP, secs: 2 }]).d;
  assert.equal(r.armed, false);
  near(r.pos[2], 0, 0.06, "on the floor");
});

test("the crash check stops the motors, it cannot take off upside down, and Reset puts it right", () => {
  const e = new Engine();
  const hold = (secs: number, button = false) => { for (let i = 0; i < secs * 100; i++) { e.button = button; e.advance(0.0100001); } };
  hold(1.1, true);
  hold(2);
  assert.equal(e.drone.armed, true);
  e.sim!.body.setTranslation({ x: 0, y: 0, z: 0.06 }, true);
  e.sim!.body.setRotation({ x: 1, y: 0, z: 0, w: 0 }, true); // on its back
  hold(3);
  assert.equal(e.drone.armed, false);
  assert.equal(e.drone.crashed, true);
  assert.equal(e.map.mode, "LANDED");
  hold(1.2, true);
  assert.equal(e.drone.armed, false);
  assert.match(e.log.map((l) => l.text).join(), /Reset/);
  hold(0.2);
  e.reset();
  hold(1.1, true);
  hold(3);
  near(e.drone.pos[2], 1, 0.05, "flies again");
});

test("the same seed gives the same flight", () => {
  const a = fly([TAKEOFF, { q: PALM_UP, secs: 3 }], wind(3, 0.5), new FlightSim(11)).d, b = fly([TAKEOFF, { q: PALM_UP, secs: 3 }], wind(3, 0.5), new FlightSim(11)).d;
  assert.deepEqual(a.pos, b.pos);
});
