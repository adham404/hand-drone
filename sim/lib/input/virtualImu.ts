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
 * Hand orientation from MediaPipe's world landmarks (metres, hand-centred): 0 wrist, 5 index knuckle,
 * 9 middle knuckle, 17 little-finger knuckle.
 */
export function handQuat(world: Landmark[], hand: Handedness): Quat {
  const p0 = camToWorld(world[0]), p5 = camToWorld(world[5]), p9 = camToWorld(world[9]), p17 = camToWorld(world[17]);
  const X = norm(sub(p9, p0));
  // across the palm, pointing left when the palm faces down, for either hand
  const across = hand === "Right" ? sub(p5, p17) : sub(p17, p5);
  const Z = norm(cross(X, across));
  const Y = cross(Z, X);
  return quatFromBasis(X, Y, Z);
}

/** Spherical interpolation, for smoothing the camera's jitter. */
export function slerp(a: Quat, b: Quat, t: number): Quat {
  let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  let bb = b;
  if (dot < 0) {
    dot = -dot;
    bb = [-b[0], -b[1], -b[2], -b[3]];
  }
  if (dot > 0.9995) {
    return qNormalize([a[0] + t * (bb[0] - a[0]), a[1] + t * (bb[1] - a[1]), a[2] + t * (bb[2] - a[2]), a[3] + t * (bb[3] - a[3])]);
  }
  const th = Math.acos(dot), s = Math.sin(th);
  const wa = Math.sin((1 - t) * th) / s, wb = Math.sin(t * th) / s;
  return [wa * a[0] + wb * bb[0], wa * a[1] + wb * bb[1], wa * a[2] + wb * bb[2], wa * a[3] + wb * bb[3]];
}

/** The hand turned palm-up: what the mapping is fed when the hand leaves the frame, so the drone pauses. */
export const PALM_UP: Quat = [0, 1, 0, 0];

export interface VirtualImuOptions {
  hand: Handedness;
  /** metres of hand height per full image height (about the camera's view height at arm's length) */
  heightScale: number;
  /** smoothing per camera frame, 0 (frozen) .. 1 (raw) */
  smoothing: number;
  /** seconds without a hand before it counts as gone (the drone pauses) */
  lostAfter: number;
}

export const DEFAULT_IMU_OPTIONS: VirtualImuOptions = { hand: "Right", heightScale: 0.45, smoothing: 0.45, lostAfter: 0.3 };

/** Stateful filter: feed it each camera result, read q and h every control tick. */
export class VirtualImu {
  q: Quat = PALM_UP;
  h = 0;
  seen = false;
  lastSeen = -Infinity;
  opts: VirtualImuOptions;
  constructor(opts: VirtualImuOptions = DEFAULT_IMU_OPTIONS) {
    this.opts = opts;
  }

  update(t: number, world: Landmark[] | null, image: Landmark[] | null): void {
    if (!world || !image) return;
    const q = handQuat(world, this.opts.hand);
    const h = (0.5 - image[9].y) * this.opts.heightScale;
    const a = this.opts.smoothing;
    this.q = this.seen ? slerp(this.q, q, a) : q;
    this.h = this.seen ? this.h + a * (h - this.h) : h;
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
