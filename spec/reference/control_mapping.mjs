// Reference implementation of the hand -> drone control mapping (spec/control-mapping.md).
//
// This file is the source of truth. The simulator (TypeScript) and the band firmware (C) are
// ports of it, and both must reproduce spec/fixtures/control-mapping.json within 1e-4.
// No dependencies, no I/O, deterministic: step(state, input, params) -> { state, output }.

export const DEFAULT_PARAMS = Object.freeze({
  tiltDeadzoneDeg: 8,     // hand tilt with no response
  tiltMaxDeg: 35,         // hand tilt for full forward/sideways speed
  twistDeadzoneDeg: 10,   // hand twist with no turning
  twistMaxDeg: 45,        // hand twist for full turn rate
  expo: 0.3,              // 0 = linear, 1 = fully cubic (finer control near centre)
  heightGain: 5,          // metres of drone altitude per metre of hand height
  altMin: 0.3,            // m, lowest altitude target while flying
  altMax: 3.0,            // m, highest altitude target (indoor ceiling)
  takeoffAlt: 1.0,        // m, hover altitude after take-off
  climbKp: 1.0,           // full climb command per metre of altitude error
  palmDownCos: 0.6,       // hand-up · world-up above this = palm down (within ~53°)
  palmUpCos: -0.3,        // below this = palm up (turned over more than ~107°)
  engageHoldS: 0.3,       // palm down this long to engage
  buttonHoldS: 1.0,       // button hold for take-off / land
  doublePressS: 0.4,      // max press length and gap for a double press (emergency stop)
  landedAlt: 0.05,        // m, LANDING -> LANDED below this
});

export const State = Object.freeze({
  LANDED: 'LANDED',
  PAUSED: 'PAUSED',     // flying, hovering, ignoring hand motion
  ENGAGED: 'ENGAGED',   // flying, following the hand
  LANDING: 'LANDING',
});

export function initialState() {
  return {
    mode: State.LANDED,
    targetAlt: 0,
    q0: null,           // neutral hand orientation captured on engage
    h0: 0,              // neutral hand height captured on engage
    alt0: 0,            // altitude target when engaged
    palmDownSince: null,
    // button tracking
    btnDown: false,
    btnDownAt: 0,
    btnHoldFired: false,
    lastShortReleaseAt: null,
  };
}

// ---------- maths helpers ----------
const DEG = Math.PI / 180;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export function qNormalize([w, x, y, z]) {
  const n = Math.hypot(w, x, y, z) || 1;
  return [w / n, x / n, y / n, z / n];
}
export function qConj([w, x, y, z]) { return [w, -x, -y, -z]; }
export function qMul(a, b) {
  const [aw, ax, ay, az] = a, [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}
/** Quaternion from intrinsic Z-Y-X (yaw, pitch, roll) angles in radians. */
export function qFromEuler(yaw, pitch, roll) {
  const cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2);
  const cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
  const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2);
  return [
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  ];
}
/** Intrinsic Z-Y-X angles {yaw, pitch, roll} in radians. */
export function qToEuler([w, x, y, z]) {
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(clamp(2 * (w * y - z * x), -1, 1));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { yaw, pitch, roll };
}
/** World-frame z component of the hand's +z axis (out of the back of the hand). */
export function handUpDot([w, x, y, z]) {
  return 1 - 2 * (x * x + y * y);
}

/** Deadzone + expo response curve: angle (rad) -> -1..1. */
export function curve(angle, deadzoneDeg, maxDeg, expo) {
  const a = Math.abs(angle) / DEG;
  const t = clamp((a - deadzoneDeg) / (maxDeg - deadzoneDeg), 0, 1);
  const shaped = (1 - expo) * t + expo * t * t * t;
  return shaped === 0 ? 0 : Math.sign(angle) * shaped; // never -0
}

// ---------- button ----------
// Returns 'hold' (once per press, after buttonHoldS), 'double' (on the second press-down of a
// quick double press) or null.
function buttonEvent(s, pressed, t, p) {
  let ev = null;
  if (pressed && !s.btnDown) {
    if (s.lastShortReleaseAt !== null && t - s.lastShortReleaseAt <= p.doublePressS) {
      ev = 'double';
      s.lastShortReleaseAt = null;
      s.btnHoldFired = true; // this press is consumed
    } else {
      s.btnHoldFired = false;
    }
    s.btnDown = true;
    s.btnDownAt = t;
  } else if (pressed && s.btnDown) {
    if (!s.btnHoldFired && t - s.btnDownAt >= p.buttonHoldS) {
      ev = 'hold';
      s.btnHoldFired = true;
    }
  } else if (!pressed && s.btnDown) {
    const short = !s.btnHoldFired && t - s.btnDownAt <= p.doublePressS;
    s.lastShortReleaseAt = short ? t : null;
    s.btnDown = false;
  }
  return ev;
}

/**
 * One control tick.
 * @param state  from initialState() or a previous step (not mutated)
 * @param input  { t: s, q: [w,x,y,z] hand orientation in world (z up), h: hand height m,
 *                 button: bool, droneAlt: m (telemetry) }
 * @returns { state, output: { mode, roll, pitch, yaw, climb, targetAlt, events[] } }
 *   roll +1 = strafe right, pitch +1 = forward, yaw +1 = turn clockwise (seen from above),
 *   climb +1 = full climb rate. All in -1..1.
 */
export function step(state, input, params = DEFAULT_PARAMS) {
  const p = params;
  const s = { ...state };
  const events = [];
  const q = qNormalize(input.q);
  const up = handUpDot(q);
  const ev = buttonEvent(s, !!input.button, input.t, p);

  const flying = s.mode === State.PAUSED || s.mode === State.ENGAGED;

  // Emergency stop beats everything.
  if (ev === 'double' && s.mode !== State.LANDED) {
    s.mode = State.LANDED;
    s.targetAlt = 0;
    s.q0 = null;
    s.palmDownSince = null;
    events.push('disarm');
  } else if (ev === 'hold' && s.mode === State.LANDED) {
    s.mode = State.PAUSED;
    s.targetAlt = p.takeoffAlt;
    s.palmDownSince = null;
    events.push('takeoff');
  } else if (ev === 'hold' && flying) {
    s.mode = State.LANDING;
    s.q0 = null;
    events.push('land');
  }

  // Engage / pause.
  if (s.mode === State.PAUSED && !events.length) {
    if (up > p.palmDownCos) {
      if (s.palmDownSince === null) s.palmDownSince = input.t;
      if (input.t - s.palmDownSince >= p.engageHoldS) {
        s.mode = State.ENGAGED;
        s.q0 = q;
        s.h0 = input.h;
        s.alt0 = s.targetAlt;
        events.push('engage');
      }
    } else {
      s.palmDownSince = null;
    }
  } else if (s.mode === State.ENGAGED && up < p.palmUpCos) {
    s.mode = State.PAUSED;
    s.q0 = null;
    s.palmDownSince = null;
    events.push('pause');
  }

  if (s.mode === State.LANDING && input.droneAlt < p.landedAlt) {
    s.mode = State.LANDED;
    s.targetAlt = 0;
  }

  // Outputs.
  let roll = 0, pitch = 0, yaw = 0, climb = 0;
  if (s.mode === State.ENGAGED) {
    const rel = qMul(qConj(s.q0), q); // rotation from neutral, in the neutral hand frame
    const e = qToEuler(rel);
    pitch = curve(e.pitch, p.tiltDeadzoneDeg, p.tiltMaxDeg, p.expo);   // fingers down -> forward
    roll = curve(e.roll, p.tiltDeadzoneDeg, p.tiltMaxDeg, p.expo);     // tilt right -> strafe right
    yaw = 0 - curve(e.yaw, p.twistDeadzoneDeg, p.twistMaxDeg, p.expo);    // twist clockwise -> turn clockwise
    s.targetAlt = clamp(s.alt0 + p.heightGain * (input.h - s.h0), p.altMin, p.altMax);
  }
  if (s.mode === State.ENGAGED || s.mode === State.PAUSED) {
    climb = clamp(p.climbKp * (s.targetAlt - input.droneAlt), -1, 1);
  }

  return {
    state: s,
    output: { mode: s.mode, roll, pitch, yaw, climb, targetAlt: s.targetAlt, events },
  };
}
