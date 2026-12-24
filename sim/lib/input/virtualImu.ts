// Camera hand landmarks -> the same signals the band's IMU produces: hand orientation q (hand frame in the
// world frame) and hand height h. The control mapping (lib/control/mapping.ts) then runs unchanged, so what
// you practise here is what the real band does.
//
// Frames (spec/control-mapping.md):
//   world: x forward (from the user toward the screen/camera), y to the user's left, z up
//          (only differences from the engage pose matter, so a flat hand pointing at the screen is identity)
//   hand:  x toward the fingers, y to the left, z out of the back of the hand
// Camera (MediaPipe, unmirrored frame): x to the image's right (the user's left), y down, z smaller = nearer.

import { qConj, qMul, qNormalize, type Quat } from "../control/mapping.ts";
import { FOCAL, PALM_POINTS, palmPose, type PalmPose } from "./palmPose.ts";

export type Vec3 = [number, number, number];
export interface Landmark { x: number; y: number; z: number }
export type Handedness = "Right" | "Left";

/** The hand turned palm-up: what the mapping is fed when the hand leaves the frame, so the drone pauses. */
export const PALM_UP: Quat = [0, 1, 0, 0];

export interface VirtualImuOptions {
  /** which hand is flying; "Auto" asks the tracker */
  hand: Handedness | "Auto";
  /** 1 = default; higher holds a still hand steadier, lower reacts faster */
  steadiness: number;
  /** seconds without a hand before it counts as gone (the drone pauses) */
  lostAfter: number;
}

export const DEFAULT_IMU_OPTIONS: VirtualImuOptions = { hand: "Auto", steadiness: 1, lostAfter: 0.5 };

/** One camera result. time is the camera's clock in seconds: the simulator's own clock can pause. */
export interface HandFrame {
  time: number;
  /** the tracker's points in the picture; its depth is not used (see palmPose.ts) */
  image: Landmark[];
  /** image width / height */
  aspect: number;
  /** the tracker's guess at which hand this is, and how sure it is (0..1) */
  label?: Handedness;
  score?: number;
}

// Adaptive smoothing (the "1 euro" filter, Casiez et al. 2012): the cutoff rises with speed, so a still hand is
// steady and a moving one is not held back. Tuned in tests/virtualImu.test.ts.
const RATE_CUTOFF = 1.0; // Hz, for the speed estimate
// Hz, Hz per rad/s, and the rad/s of tracking noise to ignore about the hand's x (sideways tilt, measured across the
// narrow palm, so the noisiest), y (forward tilt) and z (twist)
const ANGLE = { min: 0.9, gain: 3.2, idle: [0.5, 0.3, 0.3] };
const HEIGHT = { min: 0.9, gain: 14, idle: 0.01 }; // Hz, Hz per m/s, m/s to ignore
const DEPTH_CUTOFF = 0.5; // Hz: the distance to the camera changes slowly
const MISFIT = 0.03; // image heights: points that fit no palm better than this are a tracking error
const FLIP = 1; // rad: no hand turns this far between two frames, so it is a misreading...
const FLIP_HOLD = 0.15; // s: ...unless it is still there after this long
const EDGE = 0.06; // of the picture: closer than this the hand is about to leave it
const HIGH = 0.56; // wrist above this: the hand is level with the lens and seen edge-on, so its turns are guesswork
const SIDE = 0.25; // sideways the tracker gets worse well before the edge: a level hand reads as tilted
const KNUCKLES = 0.086; // m from the wrist
const TILT_FROM = 0.14, TILT_TO = 0.35; // rad of tilt over which up and down movement counts less...
const TILTED_HEIGHT = 0.25; // ...down to this share
const LEVEL_CUTOFF = 0.4; // Hz: where a tilt began is taken a moment back, as the arm often moves just before the hand
const VOTES = 3; // summed certainty that decides, or changes, which hand it is

const blend = (cutoff: number, dt: number) => 1 - Math.exp(-2 * Math.PI * cutoff * dt);

/** The rotation from a to b as an axis times an angle (rad), in a's frame. */
function turn(a: Quat, b: Quat): Vec3 {
  let [w, x, y, z] = qMul([a[0], -a[1], -a[2], -a[3]], b);
  if (w < 0) [w, x, y, z] = [-w, -x, -y, -z];
  const n = Math.hypot(x, y, z);
  if (n < 1e-9) return [0, 0, 0];
  const k = (2 * Math.atan2(n, w)) / n;
  return [x * k, y * k, z * k];
}

/** How far b leans from a, ignoring twist (rad): the angle between the backs of the two hands. */
function tiltBetween(a: Quat, b: Quat): number {
  const [, x, y] = qMul(b, qConj(a));
  return Math.acos(Math.max(-1, Math.min(1, 1 - 2 * (x * x + y * y))));
}

/** Stateful filter: feed it each camera result, read q and h every control tick. */
export class VirtualImu {
  q: Quat = PALM_UP;
  h = 0;
  /** the hand in use, once known */
  hand: Handedness = "Right";
  lastSeen = -Infinity;
  opts: VirtualImuOptions;
  private seen = false;
  private time = 0;
  private rawQ: Quat = PALM_UP;
  private rawH = 0;
  private levelH = 0;
  private knuckleY = 0;
  /** the hand's pose when it took control; tilts are then measured from it about the screen's axes (see read) */
  neutral: Quat | null = null;
  private spin: Vec3 = [0, 0, 0];
  private lift = 0;
  private depth = 0.5;
  private pose: PalmPose | null = null;
  /** which way the hand is off the part of the picture where it is read well, if any */
  leaving: "bottom" | "top" | "side" | null = null;
  private votes = 0; // + right, - left
  constructor(opts: VirtualImuOptions = DEFAULT_IMU_OPTIONS) {
    this.opts = opts;
  }

  /** t: the simulator's clock. flying: the drone is following the hand, so do not change which hand it is. */
  update(t: number, f: HandFrame, flying = false): void {
    const dt = f.time - this.time;
    if (this.seen && dt <= 0) return;
    const fresh = !this.seen || dt > this.opts.lostAfter;
    if (fresh) this.votes = 0;

    const before = this.hand;
    if (this.opts.hand !== "Auto") this.hand = this.opts.hand;
    else if (f.label) {
      this.votes = Math.max(-VOTES, Math.min(VOTES, this.votes + (f.label === "Right" ? 1 : -1) * (f.score ?? 1)));
      const says: Handedness = this.votes > 0 ? "Right" : "Left";
      if (!flying && (fresh || Math.abs(this.votes) >= VOTES * 0.99)) this.hand = says;
    }

    if (fresh || before !== this.hand) this.pose = null;
    const pose = palmPose(f.image, f.aspect, this.hand, this.pose);
    if (pose.error > MISFIT) {
      this.pose = null; // look for the hand afresh; until then the last good reading stands
      return;
    }
    const restart = fresh || before !== this.hand;
    if (!restart && dt < FLIP_HOLD && Math.hypot(...turn(this.rawQ, pose.q)) > FLIP) return;
    this.pose = pose;
    const q = pose.q;
    const wrist = f.image[0].y;
    // Height is the knuckles': people tilt a hand about them, which swings the wrist up to 7 cm.
    const y = (f.image[5].y + f.image[9].y + f.image[13].y + f.image[17].y) / 4;
    const depth = -pose.t[0] - KNUCKLES * (1 - 2 * (q[2] * q[2] + q[3] * q[3])); // of the knuckles, nearer than the wrist
    const palm = PALM_POINTS.map((k) => f.image[k]);
    this.leaving = palm.some((p) => p.y > 1 - EDGE) ? "bottom" : wrist < HIGH ? "top"
      : palm.some((p) => p.x < SIDE || p.x > 1 - SIDE) ? "side" : null;
    if (restart) {
      // a new hand: start here. h carries on from its last value; only its changes matter.
      this.depth = depth;
      this.q = q;
      this.spin = [0, 0, 0];
      this.lift = 0;
      this.rawH = this.levelH = this.h;
    } else {
      this.depth += blend(DEPTH_CUTOFF, dt) * (depth - this.depth);
      // height adds up from movements, so a change of distance alone does not move the drone
      // A hand never tilts about one exact point, so while it is tilted its height moves less from where the tilt
      // began. Level again, it counts in full, so nothing is lost on the way back.
      const tilt = this.neutral ? tiltBetween(this.neutral, q) : 0;
      const counts = 1 - (1 - TILTED_HEIGHT) * Math.min(1, Math.max(0, (tilt - TILT_FROM) / (TILT_TO - TILT_FROM)));
      const dh = ((this.knuckleY - y) * this.depth) / FOCAL;
      this.rawH += dh;
      if (tilt <= TILT_FROM) this.levelH += blend(LEVEL_CUTOFF, dt) * (this.rawH - this.levelH);
      const height = this.levelH + counts * (this.rawH - this.levelH);
      const r = blend(RATE_CUTOFF, dt), w = turn(this.rawQ, q);
      this.spin = this.spin.map((v, k) => v + r * (w[k] / dt - v)) as Vec3;
      this.lift += r * (dh / dt - this.lift);
      const steady = Math.max(0.1, this.opts.steadiness);
      // each axis on its own, so noise about one does not loosen the others
      const left = turn(this.q, q).map((v, k) => v * blend(ANGLE.min / steady + ANGLE.gain * Math.max(0, Math.abs(this.spin[k]) - ANGLE.idle[k]), dt));
      const half = Math.hypot(...left) / 2, sinc = half < 1e-9 ? 0.5 : Math.sin(half) / (2 * half);
      this.q = qNormalize(qMul(this.q, [Math.cos(half), left[0] * sinc, left[1] * sinc, left[2] * sinc]));
      this.h += blend(HEIGHT.min / steady + HEIGHT.gain * Math.max(0, Math.abs(this.lift) - HEIGHT.idle), dt) * (height - this.h);
    }
    this.rawQ = q;
    this.knuckleY = y;
    this.time = f.time;
    this.seen = true;
    this.lastSeen = t;
  }

  /**
   * The signal for the mapping at time t: palm-up (pause) once the hand has been gone for lostAfter.
   * With a neutral pose set, q is the turn since then about the screen's axes, as if the hand had been level and
   * pointing straight at the screen. Hands rest pointing inwards and upwards; measured along the fingers instead,
   * a tilt toward the screen would also slide the drone sideways.
   */
  read(t: number): { q: Quat; h: number; present: boolean } {
    const present = this.seen && t - this.lastSeen <= this.opts.lostAfter;
    return { q: !present ? PALM_UP : this.neutral ? qMul(this.q, qConj(this.neutral)) : this.q, h: this.h, present };
  }
}

/** Keyboard "hand": keys tilt, twist and raise a virtual hand, so the keyboard drives the same mapping. */
export function keyboardQuat(pitchDeg: number, rollDeg: number, yawDeg: number, palmUp: boolean): Quat {
  const d = Math.PI / 180;
  const cy = Math.cos((yawDeg * d) / 2), sy = Math.sin((yawDeg * d) / 2);
  const cp = Math.cos((pitchDeg * d) / 2), sp = Math.sin((pitchDeg * d) / 2);
  const cr = Math.cos((rollDeg * d) / 2), sr = Math.sin((rollDeg * d) / 2);
  const q: Quat = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
  return palmUp ? qMul(q, PALM_UP) : q;
}
