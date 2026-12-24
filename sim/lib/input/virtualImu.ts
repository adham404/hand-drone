// Camera hand landmarks -> the same signals the band's IMU produces: hand orientation q (hand frame in the
// world frame) and hand height h. The control mapping (lib/control/mapping.ts) then runs unchanged, so what
// you practise here is what the real band does.
//
// Frames (spec/control-mapping.md):
//   world: x forward (from the user toward the screen/camera), y to the user's left, z up
//          (only differences from the engage pose matter, so a flat hand pointing at the screen is identity)
//   hand:  x toward the fingers, y to the left, z out of the back of the hand
// Camera (MediaPipe, unmirrored frame): x to the image's right (the user's left), y down, z smaller = nearer.

import { qMul, qNormalize, type Quat } from "../control/mapping.ts";

export type Vec3 = [number, number, number];
export interface Landmark { x: number; y: number; z: number }
export type Handedness = "Right" | "Left";

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a: Vec3): Vec3 => {
  const n = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / n, a[1] / n, a[2] / n];
};

/** A camera-frame vector in the world frame (the user faces the camera). */
export function camToWorld(l: Landmark): Vec3 {
  return [-l.z, l.x, -l.y];
}

/** Rotation matrix with columns X, Y, Z (each a world vector) -> unit quaternion [w, x, y, z]. */
export function quatFromBasis(X: Vec3, Y: Vec3, Z: Vec3): Quat {
  const m00 = X[0], m10 = X[1], m20 = X[2];
  const m01 = Y[0], m11 = Y[1], m21 = Y[2];
  const m02 = Z[0], m12 = Z[1], m22 = Z[2];
  const tr = m00 + m11 + m22;
  let q: Quat;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s];
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    q = [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s];
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    q = [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s];
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    q = [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
  }
  return qNormalize(q);
}

/**
 * Hand orientation from MediaPipe's world landmarks (metres, hand-centred). Every point of the rigid palm takes
 * part, so one badly tracked point cannot swing the result: 0 wrist, 5/9/13/17 index to little-finger knuckles.
 */
export function handQuat(world: Landmark[], hand: Handedness): Quat {
  const [p0, p5, p9, p13, p17] = [0, 5, 9, 13, 17].map((i) => camToWorld(world[i]));
  // fingers: wrist to the middle of the three central knuckles (their sideways offsets cancel)
  const X = norm([0, 1, 2].map((k) => (p5[k] + p9[k] + p13[k]) / 3 - p0[k]) as Vec3);
  // across the palm: the least-squares line through the four knuckles, little finger -> index
  const line = [0, 1, 2].map((k) => 3 * (p5[k] - p17[k]) + (p9[k] - p13[k])) as Vec3;
  // pointing left when the palm faces down, for either hand
  const across: Vec3 = hand === "Right" ? line : [-line[0], -line[1], -line[2]];
  const Z = norm(cross(X, across));
  const Y = cross(Z, X);
  return quatFromBasis(X, Y, Z);
}

/**
 * Metres per image height at the hand's distance: the tracker gives the hand both in metres and in the picture, so
 * the ratio of the two sizes is the scale. aspect = image width / height.
 */
export function metresPerImageHeight(world: Landmark[], image: Landmark[], aspect: number): number | null {
  const spread = (pts: Landmark[], kx: number) => {
    const n = pts.length, mx = pts.reduce((a, p) => a + p.x, 0) / n, my = pts.reduce((a, p) => a + p.y, 0) / n;
    return Math.sqrt(pts.reduce((a, p) => a + (kx * (p.x - mx)) ** 2 + (p.y - my) ** 2, 0) / n);
  };
  const w = spread(world, 1), im = spread(image, aspect);
  if (!(im > 0.005) || !(w > 0.005)) return null;
  const s = w / im;
  return s > 0.1 && s < 3 ? s : null; // about 12 cm to 3.6 m away: outside that it is a tracking error
}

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

export const DEFAULT_IMU_OPTIONS: VirtualImuOptions = { hand: "Auto", steadiness: 1, lostAfter: 0.3 };

/** One camera result. time is the camera's clock in seconds: the simulator's own clock can pause. */
export interface HandFrame {
  time: number;
  world: Landmark[];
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
const SCALE_CUTOFF = 0.3; // Hz: the distance to the camera changes slowly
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
  private wristY = 0;
  private spin: Vec3 = [0, 0, 0];
  private lift = 0;
  private scale = 0.45;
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

    const q = handQuat(f.world, this.hand);
    const y = f.image[0].y; // the wrist: tilting the hand does not move it
    const s = metresPerImageHeight(f.world, f.image, f.aspect);
    if (fresh || before !== this.hand) {
      // a new hand: start here. h carries on from its last value; only its changes matter.
      if (s) this.scale = s;
      this.q = q;
      this.spin = [0, 0, 0];
      this.lift = 0;
      this.rawH = this.h;
    } else {
      if (s) this.scale += blend(SCALE_CUTOFF, dt) * (s - this.scale);
      // height adds up from movements, so a change of scale alone does not move the drone
      const dh = (this.wristY - y) * this.scale;
      this.rawH += dh;
      const r = blend(RATE_CUTOFF, dt), w = turn(this.rawQ, q);
      this.spin = this.spin.map((v, k) => v + r * (w[k] / dt - v)) as Vec3;
      this.lift += r * (dh / dt - this.lift);
      const steady = Math.max(0.1, this.opts.steadiness);
// each axis on its own, so noise about one does not loosen the others
      const left = turn(this.q, q).map((v, k) => v * blend(ANGLE.min / steady + ANGLE.gain * Math.max(0, Math.abs(this.spin[k]) - ANGLE.idle[k]), dt));
      const half = Math.hypot(...left) / 2, sinc = half < 1e-9 ? 0.5 : Math.sin(half) / (2 * half);
      this.q = qNormalize(qMul(this.q, [Math.cos(half), left[0] * sinc, left[1] * sinc, left[2] * sinc]));
      this.h += blend(HEIGHT.min / steady + HEIGHT.gain * Math.max(0, Math.abs(this.lift) - HEIGHT.idle), dt) * (this.rawH - this.h);
    }
    this.rawQ = q;
    this.wristY = y;
    this.time = f.time;
    this.seen = true;
    this.lastSeen = t;
  }

  /** The signal for the mapping at time t: palm-up (pause) once the hand has been gone for lostAfter. */
  read(t: number): { q: Quat; h: number; present: boolean } {
    const present = this.seen && t - this.lastSeen <= this.opts.lostAfter;
    return { q: present ? this.q : PALM_UP, h: this.h, present };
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
