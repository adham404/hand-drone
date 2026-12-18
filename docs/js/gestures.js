// Gesture -> flight command mapping.
// Pure functions, no DOM, so the same logic can be ported to the ground-station firmware later.
//
// Input: 21 MediaPipe hand landmarks, each {x, y, z} normalised to the camera frame (0..1).
// Output: { mode, throttle, roll, pitch, yaw, pinch } with axes in -1..1.
//
//   open palm  -> FLY: hand position steers the drone
//       left/right  -> roll (strafe)
//       up/down     -> throttle (climb/descend)
//       closer/away -> pitch (forward/back), relative to a calibrated hand size
//       tilt hand   -> yaw
//   fist       -> HOLD: hover in place
//   pinch      -> pinch flag (held ~0.6 s toggles takeoff/land in the sim)

const DEADZONE = 0.08;

const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);

function shape(v, gain = 1) {
  const s = Math.sign(v);
  const m = Math.max(0, Math.abs(v) - DEADZONE) / (1 - DEADZONE);
  return Math.max(-1, Math.min(1, s * m * gain));
}

export function handSize(lm) {
  return dist(lm[0], lm[9]); // wrist -> middle-finger knuckle
}

export function extendedFingers(lm) {
  const wrist = lm[0];
  const pairs = [[8, 6], [12, 10], [16, 14], [20, 18]]; // [tip, pip]
  return pairs.filter(([tip, pip]) => dist(lm[tip], wrist) > dist(lm[pip], wrist) * 1.1).length;
}

export function isPinch(lm) {
  return dist(lm[4], lm[8]) < handSize(lm) * 0.3;
}

/**
 * @param lm        landmarks, or null if no hand is visible
 * @param baseSize  calibrated neutral hand size (null = not calibrated yet)
 * @param mirrored  true if x is in raw camera space (selfie view): user's right = smaller x
 */
export function toCommand(lm, baseSize, { mirrored = true } = {}) {
  const idle = { mode: 'none', throttle: 0, roll: 0, pitch: 0, yaw: 0, pinch: false };
  if (!lm) return idle;

  const pinch = isPinch(lm);
  const fingers = extendedFingers(lm);

  if (pinch) return { ...idle, mode: 'pinch', pinch: true };
  if (fingers <= 1) return { ...idle, mode: 'hold' };
  if (fingers < 3) return idle;

  const c = lm[9];
  const dx = (c.x - 0.5) * 2 * (mirrored ? -1 : 1);
  const dy = (0.5 - c.y) * 2;

  const size = handSize(lm);
  const base = baseSize ?? size;
  const depth = (size - base) / base; // >0 hand closer to camera

  // Tilt: angle of wrist -> middle knuckle away from vertical.
  const v = { x: (lm[9].x - lm[0].x) * (mirrored ? -1 : 1), y: lm[0].y - lm[9].y };
  const tilt = Math.atan2(v.x, v.y) / (Math.PI / 4);

  return {
    mode: 'fly',
    roll: shape(dx, 1.4),
    throttle: shape(dy, 1.4),
    pitch: shape(depth * 2.5),
    yaw: shape(tilt),
    pinch: false,
  };
}
