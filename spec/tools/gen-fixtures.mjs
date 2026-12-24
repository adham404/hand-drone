// Generates spec/fixtures/control-mapping.json from the reference implementation,
// after checking each scenario against the behaviour the spec describes.
// Run: node spec/tools/gen-fixtures.mjs
import { writeFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import assert from 'node:assert/strict';
import { step, initialState, qFromEuler, qMul, qConj, DEFAULT_PARAMS } from '../reference/control_mapping.mjs';

const DT = 0.01; // 100 Hz, the band's command rate
const D = Math.PI / 180;

// How a real right hand rests (measured): pointing inwards, fingers raised, leaning a little.
const BASE = qFromEuler(30 * D, -25 * D, -8 * D);
// Turns of the hand about level axes. `along` is where x points, degrees from the fingers: 0 = not set up.
const turned = (along, yaw, pitch, roll) => {
  const h = qFromEuler((30 + along) * D, 0, 0);
  return qMul(qMul(qMul(h, qFromEuler(yaw * D, pitch * D, roll * D)), qConj(h)), BASE);
};
const rel = (yaw = 0, pitch = 0, roll = 0) => turned(0, yaw, pitch, roll);
const straight = (yaw = 0, pitch = 0, roll = 0) => turned(-30, yaw, pitch, roll); // as seen by the user, not the fingers
const PALM_UP = rel(0, 0, 170);

function run(name, description, segments, checks) {
  let state = initialState();
  let t = 0;
  let alt = 0;
  const ticks = [];
  for (const seg of segments) {
    const n = Math.round(seg.duration / DT);
    for (let i = 0; i < n; i++) {
      const input = {
        t: +t.toFixed(6),
        q: seg.q,
        h: seg.h ?? 1.2,
        button: !!seg.button,
        droneAlt: seg.droneAlt ?? alt,
      };
      const r = step(state, input);
      state = r.state;
      ticks.push({ input, output: r.output });
      t += DT;
    }
    if (seg.droneAlt !== undefined) alt = seg.droneAlt;
  }
  const last = ticks.at(-1).output;
  const allEvents = ticks.flatMap((k) => k.output.events);
  checks({ ticks, last, allEvents, state });
  return { name, description, dt: DT, ticks };
}

const N = rel();
const doublePress = (q) => [{ duration: 0.1, q, button: true }, { duration: 0.15, q }, { duration: 0.1, q, button: true }];
const scenarios = [
  run('idle', 'Landed, no button: nothing happens whatever the hand does.',
    [{ duration: 0.5, q: N }, { duration: 0.5, q: rel(0, 30, 0) }],
    ({ last, allEvents }) => {
      assert.equal(last.mode, 'LANDED'); assert.equal(allEvents.length, 0); assert.equal(last.pitch, 0);
    }),

  run('short-press-does-nothing', 'A press shorter than the hold time does not take off.',
    [{ duration: 0.5, q: N, button: true }, { duration: 0.5, q: N }],
    ({ last, allEvents }) => { assert.equal(last.mode, 'LANDED'); assert.equal(allEvents.length, 0); }),

  run('takeoff', 'Hold the button 1 s: take off to 1 m, hover (PAUSED), climb command positive.',
    [{ duration: 1.1, q: PALM_UP, button: true }, { duration: 0.2, q: PALM_UP }],
    ({ last, allEvents }) => {
      assert.deepEqual(allEvents, ['takeoff']); assert.equal(last.mode, 'PAUSED');
      assert.equal(last.targetAlt, 1.0); assert.equal(last.climb, 1);
    }),

  run('engage-and-tilt', 'After take-off, palm down 0.3 s engages; tilting forward 20° and right 20° flies forward-right.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.5, q: rel(0, 20, 20) },
    ],
    ({ last, allEvents }) => {
      assert.deepEqual(allEvents, ['takeoff', 'engage']); assert.equal(last.mode, 'ENGAGED');
      assert.ok(last.pitch > 0.2 && last.pitch < 0.6, `pitch ${last.pitch}`);
      assert.ok(last.roll > 0.2 && last.roll < 0.6, `roll ${last.roll}`);
    }),

  run('deadzone', 'Small wobbles inside the 8° deadzone give exactly zero.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.3, q: rel(5, 6, -6) },
    ],
    ({ last }) => { assert.equal(last.pitch, 0); assert.equal(last.roll, 0); assert.equal(last.yaw, 0); }),

  run('full-scale', 'Tilt beyond 35° saturates at ±1 (back and left).',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.3, q: rel(0, -40, -40) },
    ],
    ({ last }) => { assert.equal(last.pitch, -1); assert.equal(last.roll, -1); }),

  run('twist', 'Twisting the hand clockwise (seen from above) 30° turns the drone clockwise.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.3, q: rel(-30, 0, 0) },
    ],
    ({ last }) => { assert.ok(last.yaw > 0.3 && last.yaw < 0.7, `yaw ${last.yaw}`); assert.equal(last.pitch, 0); }),

  run('raise-hand', 'Raising the hand 10 cm raises the altitude target 50 cm.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N, h: 1.2 },
      { duration: 0.3, q: N, h: 1.3 },
    ],
    ({ last }) => {
      assert.ok(Math.abs(last.targetAlt - 1.5) < 1e-9); assert.ok(Math.abs(last.climb - 0.5) < 1e-9);
    }),

  run('altitude-limits', 'The altitude target is clamped to 0.3–3.0 m.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N, h: 1.2 },
      { duration: 0.3, q: N, h: 2.2 },
    ],
    ({ last }) => { assert.equal(last.targetAlt, 3.0); }),

  run('pause-and-recentre', 'Palm up pauses (zero output, altitude held); re-engaging takes the new pose and height as neutral.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N, h: 1.2 },
      { duration: 0.3, q: rel(0, 25, 0), h: 1.3, droneAlt: 1.5 },
      { duration: 0.3, q: PALM_UP, h: 1.0, droneAlt: 1.5 },
      { duration: 0.5, q: rel(0, 25, 0), h: 0.9, droneAlt: 1.5 },
    ],
    ({ last, allEvents }) => {
      assert.deepEqual(allEvents, ['takeoff', 'engage', 'pause', 'engage']);
      assert.equal(last.pitch, 0, 'new neutral includes the 25° tilt');
      assert.ok(Math.abs(last.targetAlt - 1.5) < 1e-9, 'altitude kept across the pause');
    }),

  run('land', 'Holding the button 1 s while flying lands; LANDED once below 5 cm.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.2, q: PALM_UP, droneAlt: 0.5 },
      { duration: 0.2, q: PALM_UP, droneAlt: 0.02 },
    ],
    ({ last, allEvents }) => { assert.deepEqual(allEvents, ['takeoff', 'land']); assert.equal(last.mode, 'LANDED'); }),

  run('emergency-stop', 'A quick double press while flying disarms immediately.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.1, q: N, button: true },
      { duration: 0.15, q: N },
      { duration: 0.1, q: N, button: true },
      { duration: 0.2, q: N },
    ],
    ({ last, allEvents }) => {
      assert.deepEqual(allEvents, ['takeoff', 'engage', 'disarm']); assert.equal(last.mode, 'LANDED');
      assert.equal(last.climb, 0);
    }),

  run('slow-double-press-is-not-stop', 'Two presses with a gap longer than 0.4 s do not disarm.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.1, q: PALM_UP, button: true },
      { duration: 0.6, q: PALM_UP },
      { duration: 0.1, q: PALM_UP, button: true },
      { duration: 0.2, q: PALM_UP },
    ],
    ({ last, allEvents }) => { assert.deepEqual(allEvents, ['takeoff']); assert.equal(last.mode, 'PAUSED'); }),
  run('forward-setup', 'Landed double press, rest, tilt forward: forward is learned, and that same tilt then flies straight.',
    [
      ...doublePress(N), { duration: 0.6, q: N }, { duration: 0.8, q: straight(4, 32, 0) }, { duration: 0.3, q: N },
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.3, q: straight(0, 30, 0) },
    ],
    ({ last, allEvents, state }) => {
      assert.deepEqual(allEvents, ['setup', 'setupReady', 'setupDone', 'takeoff', 'engage']);
      assert.ok(Math.abs(state.forward / D + 30) < 5, `forward ${state.forward / D}`);
      assert.ok(last.pitch > 0.6, `pitch ${last.pitch}`); assert.equal(last.roll, 0); assert.equal(last.yaw, 0);
    }),

  run('no-setup-slides', 'Without the setup the same tilt also slides the drone sideways: why the setup exists.',
    [
      { duration: 1.1, q: PALM_UP, button: true },
      { duration: 0.5, q: PALM_UP, droneAlt: 1.0 },
      { duration: 0.5, q: N },
      { duration: 0.3, q: straight(0, 30, 0) },
    ],
    ({ last }) => { assert.ok(last.pitch > 0.4); assert.ok(last.roll > 0.15, `roll ${last.roll}`); }),

  run('setup-wrong-way', 'A backward tilt is refused and the old direction kept.',
    [...doublePress(N), { duration: 0.6, q: N }, { duration: 0.8, q: straight(0, -30, 0) }],
    ({ allEvents, state }) => { assert.deepEqual(allEvents, ['setup', 'setupReady', 'setupFail']); assert.equal(state.forward, 0); }),

  run('setup-timeout', 'No tilt within 10 s: the setup gives up and nothing changes.',
    [...doublePress(N), { duration: 10.2, q: N }],
    ({ allEvents, state }) => { assert.deepEqual(allEvents, ['setup', 'setupReady', 'setupFail']); assert.equal(state.setup, null); }),

  run('setup-takeoff-cancels', 'Holding the button during the setup takes off as usual.',
    [...doublePress(N), { duration: 0.6, q: N }, { duration: 1.1, q: N, button: true }, { duration: 0.1, q: PALM_UP }],
    ({ last, allEvents, state }) => {
      assert.deepEqual(allEvents, ['setup', 'setupReady', 'takeoff']); assert.equal(state.setup, null); assert.equal(last.mode, 'PAUSED');
    }),
];

const out = {
  spec: 'spec/control-mapping.md',
  generator: 'spec/tools/gen-fixtures.mjs',
  tolerance: 1e-4,
  params: DEFAULT_PARAMS,
  scenarios,
};
const file = fileURLToPath(new URL('../fixtures/control-mapping.json', import.meta.url));
writeFileSync(file, JSON.stringify(out, (k, v) => (typeof v === 'number' ? +v.toFixed(8) : v)) + '\n');
console.log(`wrote ${scenarios.length} scenarios, ${scenarios.reduce((n, s) => n + s.ticks.length, 0)} ticks -> ${file}`);
