// Where a hand is and how it is turned, from the tracker's 2D points alone.
//
// MediaPipe's picture coordinates are good to a few pixels, but its depth is not: with the fingers pointing at the
// camera it is so wrong that a forward tilt reads as a backward one. The palm, though, is a rigid shape of known
// proportions, so its orientation and position follow from the 2D points: find the pose whose projection fits them
// best (perspective-n-point, solved by damped Gauss-Newton).

import { qConj, qMul, qNormalize, type Quat } from "../control/mapping.ts";

type Vec3 = [number, number, number];

/** Rigid palm points: wrist, thumb base, and the index to little-finger knuckles. */
export const PALM_POINTS = [0, 1, 5, 9, 13, 17] as const;
// An average adult right palm in the hand frame (x fingers, y left, z out of the back of the hand), metres.
const PALM: Vec3[] = [[0, 0, 0], [0.026, 0.026, -0.012], [0.09, 0.024, -0.002], [0.093, 0.001, 0], [0.086, -0.019, -0.003], [0.076, -0.037, -0.008]];

/** Typical webcam: 45 degrees from top to bottom. Focal length in image heights. */
export const FOCAL = 1 / (2 * Math.tan((22.5 * Math.PI) / 180));

export interface PalmPose {
  /** hand -> world (x toward the camera, y to the user's left, z up) */
  q: Quat;
  /** wrist position in the world, metres; the camera is the origin */
  t: Vec3;
  /** how far the fit misses the tracked points, as a fraction of the image height */
  error: number;
}

const rotate = ([w, x, y, z]: Quat, v: Vec3): Vec3 => {
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx];
};
const expQ = (r: Vec3): Quat => {
  const a = Math.hypot(...r), k = a < 1e-9 ? 0.5 : Math.sin(a / 2) / a;
  return [Math.cos(a / 2), r[0] * k, r[1] * k, r[2] * k];
};
const logQ = (q: Quat): Vec3 => {
  const s = q[0] < 0 ? -1 : 1, n = Math.hypot(q[1], q[2], q[3]);
  const k = n < 1e-9 ? 2 : (2 * Math.atan2(n, s * q[0])) / n;
  return [s * q[1] * k, s * q[2] * k, s * q[3] * k];
};

/** Solve A x = b for a small symmetric positive matrix (Gaussian elimination). */
function solve(A: number[][], b: number[]): number[] {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let r = i + 1; r < n; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r;
    [M[i], M[p]] = [M[p], M[i]];
    for (let r = i + 1; r < n; r++) {
      const f = M[r][i] / M[i][i];
      for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c];
    }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) x[i] = (M[i][n] - M[i].reduce((a, v, c) => (c > i && c < n ? a + v * x[c] : a), 0)) / M[i][i];
  return x;
}

const POOR = 0.007; // image heights: a followed pose that fits worse than this may be the wrong one
const PIXEL = 0.012; // expected error of a tracked point, in image heights (about 6 px of 480)

/** Residuals in units of their expected error: the projection of each point, then the pull toward the prior. */
function residuals(q: Quat, t: Vec3, pts: [number, number][], palm: Vec3[], prior: { q: Quat; t: Vec3; turn: number; move: number }): number[] {
  const r: number[] = [];
  palm.forEach((p, i) => {
    const v = rotate(q, p), depth = Math.max(0.05, -(v[0] + t[0]));
    r.push((FOCAL * (v[1] + t[1]) / depth - pts[i][0]) / PIXEL, (-FOCAL * (v[2] + t[2]) / depth - pts[i][1]) / PIXEL);
  });
  const d = logQ(qMul(qConj(prior.q), q));
  r.push(d[0] / prior.turn, d[1] / prior.turn, d[2] / prior.turn, (t[0] - prior.t[0]) / prior.move);
  return r;
}

function refine(q: Quat, t: Vec3, pts: [number, number][], palm: Vec3[], prior: { q: Quat; t: Vec3; turn: number; move: number }) {
  const cost = (r: number[]) => r.reduce((a, v) => a + v * v, 0);
  let r = residuals(q, t, pts, palm, prior), c = cost(r), damp = 1e-2;
  const step = (d: number[]): [Quat, Vec3] => [qNormalize(qMul(q, expQ([d[0], d[1], d[2]]))), [t[0] + d[3], t[1] + d[4], t[2] + d[5]]];
  for (let it = 0; it < 12; it++) {
    const J = [0, 1, 2, 3, 4, 5].map((k) => {
      const d = [0, 0, 0, 0, 0, 0];
      d[k] = 1e-5;
      return residuals(...step(d), pts, palm, prior).map((v, i) => (v - r[i]) / 1e-5);
    });
    const A = J.map((a) => J.map((b) => a.reduce((s, v, i) => s + v * b[i], 0))), g = J.map((a) => -a.reduce((s, v, i) => s + v * r[i], 0));
    let improved = false;
    for (let tries = 0; tries < 5 && !improved; tries++) {
      const d = solve(A.map((row, i) => row.map((v, j) => (i === j ? v * (1 + damp) + 1e-9 : v))), g);
      const [q2, t2] = step(d), r2 = residuals(q2, t2, pts, palm, prior), c2 = cost(r2);
      if (c2 < c) {
        improved = true;
        const done = c - c2 < 1e-4 * c;
        q = q2; t = t2; r = r2; c = c2; damp = Math.max(1e-6, damp / 5);
        if (done) return { q, t, r, c };
      } else damp *= 8;
    }
    if (!improved) break;
  }
  return { q, t, r, c };
}

/**
 * image: the tracker's normalised points; aspect: image width / height. last: the previous pose of the same hand,
 * which picks between the two tilts that look alike from the front. Without it, or when following it fits poorly (it
 * would otherwise follow one bad frame for good), several starting guesses are tried.
 */
export function palmPose(image: { x: number; y: number }[], aspect: number, hand: "Right" | "Left", last: PalmPose | null): PalmPose {
  const pts = PALM_POINTS.map((i): [number, number] => [(image[i].x - 0.5) * aspect, image[i].y - 0.5]);
  const palm = hand === "Right" ? PALM : PALM.map((p): Vec3 => [p[0], -p[1], p[2]]);
  const at = (depth: number): Vec3 => [-depth, (pts[0][0] * depth) / FOCAL, (-pts[0][1] * depth) / FOCAL];
  const n = PALM_POINTS.length * 2;
  const miss = (s: { r: number[] }) => PIXEL * Math.sqrt(s.r.slice(0, n).reduce((a, v) => a + v * v, 0) / n);
  const followed = last && refine(last.q, last.t, pts, palm, { q: last.q, t: last.t, turn: 0.35, move: 0.05 });
  let best = followed;
  if (!followed || miss(followed) > POOR) {
    let found: ReturnType<typeof refine> | null = null;
    const flat: Quat = [1, 0, 0, 0];
    for (const up of [false, true]) for (const pitch of [0, 0.5, 1.1]) {
      const guess = qMul([Math.cos(pitch / 2), 0, Math.sin(pitch / 2), 0], up ? [0, 1, 0, 0] : flat);
      const s = refine(guess, at(0.5), pts, palm, { q: guess, t: at(0.5), turn: 0.8, move: 0.25 });
      if (!found || s.c < found.c) found = s;
    }
    if (!followed || miss(found!) < 0.6 * miss(followed)) best = found;
  }
  return { q: best!.q, t: best!.t, error: miss(best!) };
}
