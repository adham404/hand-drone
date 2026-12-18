// TypeScript port of spec/reference/control_mapping.mjs (the source of truth).
// It must reproduce spec/fixtures/control-mapping.json: `npm run test:mapping`.
// Keep it a line-by-line port: same names, same order of operations.

export type Quat = [number, number, number, number]; // [w, x, y, z]

export interface Params {
  tiltDeadzoneDeg: number;
  tiltMaxDeg: number;
  twistDeadzoneDeg: number;
  twistMaxDeg: number;
  expo: number;
  heightGain: number;
  altMin: number;
  altMax: number;
  takeoffAlt: number;
  climbKp: number;
  palmDownCos: number;
  palmUpCos: number;
  engageHoldS: number;
  buttonHoldS: number;
  doublePressS: number;
  landedAlt: number;
}

export const DEFAULT_PARAMS: Readonly<Params> = Object.freeze({
  tiltDeadzoneDeg: 8,
  tiltMaxDeg: 35,
  twistDeadzoneDeg: 10,
  twistMaxDeg: 45,
  expo: 0.3,
  heightGain: 5,
  altMin: 0.3,
  altMax: 3.0,
  takeoffAlt: 1.0,
  climbKp: 1.0,
  palmDownCos: 0.6,
  palmUpCos: -0.3,
  engageHoldS: 0.3,
  buttonHoldS: 1.0,
  doublePressS: 0.4,
  landedAlt: 0.05,
});

export type Mode = "LANDED" | "PAUSED" | "ENGAGED" | "LANDING";
export type MappingEvent = "takeoff" | "engage" | "pause" | "land" | "disarm";

export interface MappingState {
  mode: Mode;
  targetAlt: number;
  q0: Quat | null;
  h0: number;
  alt0: number;
  palmDownSince: number | null;
  btnDown: boolean;
  btnDownAt: number;
  btnHoldFired: boolean;
  lastShortReleaseAt: number | null;
}

export interface MappingInput {
  t: number;
  q: Quat;
  h: number;
  button: boolean;
  droneAlt: number;
}

export interface MappingOutput {
  mode: Mode;
  roll: number;
  pitch: number;
  yaw: number;
  climb: number;
  targetAlt: number;
  events: MappingEvent[];
}

export function initialState(): MappingState {
  return {
    mode: "LANDED",
    targetAlt: 0,
    q0: null,
    h0: 0,
    alt0: 0,
    palmDownSince: null,
    btnDown: false,
    btnDownAt: 0,
    btnHoldFired: false,
    lastShortReleaseAt: null,
  };
}

const DEG = Math.PI / 180;
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));

export function qNormalize([w, x, y, z]: Quat): Quat {
  const n = Math.hypot(w, x, y, z) || 1;
  return [w / n, x / n, y / n, z / n];
}
export function qConj([w, x, y, z]: Quat): Quat {
  return [w, -x, -y, -z];
}
export function qMul(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}
export function qFromEuler(yaw: number, pitch: number, roll: number): Quat {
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
export function qToEuler([w, x, y, z]: Quat) {
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(clamp(2 * (w * y - z * x), -1, 1));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { yaw, pitch, roll };
}
export function handUpDot([, x, y]: Quat): number {
  return 1 - 2 * (x * x + y * y);
}

export function curve(angle: number, deadzoneDeg: number, maxDeg: number, expo: number): number {
  const a = Math.abs(angle) / DEG;
  const t = clamp((a - deadzoneDeg) / (maxDeg - deadzoneDeg), 0, 1);
  const shaped = (1 - expo) * t + expo * t * t * t;
  return shaped === 0 ? 0 : Math.sign(angle) * shaped;
}

function buttonEvent(s: MappingState, pressed: boolean, t: number, p: Params): "hold" | "double" | null {
  let ev: "hold" | "double" | null = null;
  if (pressed && !s.btnDown) {
    if (s.lastShortReleaseAt !== null && t - s.lastShortReleaseAt <= p.doublePressS) {
      ev = "double";
      s.lastShortReleaseAt = null;
      s.btnHoldFired = true;
    } else {
      s.btnHoldFired = false;
    }
    s.btnDown = true;
    s.btnDownAt = t;
  } else if (pressed && s.btnDown) {
    if (!s.btnHoldFired && t - s.btnDownAt >= p.buttonHoldS) {
      ev = "hold";
      s.btnHoldFired = true;
    }
  } else if (!pressed && s.btnDown) {
    const short = !s.btnHoldFired && t - s.btnDownAt <= p.doublePressS;
    s.lastShortReleaseAt = short ? t : null;
    s.btnDown = false;
  }
  return ev;
}

export function step(
  state: MappingState,
  input: MappingInput,
  params: Params = DEFAULT_PARAMS,
): { state: MappingState; output: MappingOutput } {
  const p = params;
  const s: MappingState = { ...state };
  const events: MappingEvent[] = [];
  const q = qNormalize(input.q);
  const up = handUpDot(q);
  const ev = buttonEvent(s, !!input.button, input.t, p);

  const flying = s.mode === "PAUSED" || s.mode === "ENGAGED";

  if (ev === "double" && s.mode !== "LANDED") {
    s.mode = "LANDED";
    s.targetAlt = 0;
    s.q0 = null;
    s.palmDownSince = null;
    events.push("disarm");
  } else if (ev === "hold" && s.mode === "LANDED") {
    s.mode = "PAUSED";
    s.targetAlt = p.takeoffAlt;
    s.palmDownSince = null;
    events.push("takeoff");
  } else if (ev === "hold" && flying) {
    s.mode = "LANDING";
    s.q0 = null;
    events.push("land");
  }

  if (s.mode === "PAUSED" && !events.length) {
    if (up > p.palmDownCos) {
      if (s.palmDownSince === null) s.palmDownSince = input.t;
      if (input.t - s.palmDownSince >= p.engageHoldS) {
        s.mode = "ENGAGED";
        s.q0 = q;
        s.h0 = input.h;
        s.alt0 = s.targetAlt;
        events.push("engage");
      }
    } else {
      s.palmDownSince = null;
    }
  } else if (s.mode === "ENGAGED" && up < p.palmUpCos) {
    s.mode = "PAUSED";
    s.q0 = null;
    s.palmDownSince = null;
    events.push("pause");
  }

  if (s.mode === "LANDING" && input.droneAlt < p.landedAlt) {
    s.mode = "LANDED";
    s.targetAlt = 0;
  }

  let roll = 0, pitch = 0, yaw = 0, climb = 0;
  if (s.mode === "ENGAGED" && s.q0) {
    const rel = qMul(qConj(s.q0), q);
    const e = qToEuler(rel);
    pitch = curve(e.pitch, p.tiltDeadzoneDeg, p.tiltMaxDeg, p.expo);
    roll = curve(e.roll, p.tiltDeadzoneDeg, p.tiltMaxDeg, p.expo);
    yaw = 0 - curve(e.yaw, p.twistDeadzoneDeg, p.twistMaxDeg, p.expo);
    s.targetAlt = clamp(s.alt0 + p.heightGain * (input.h - s.h0), p.altMin, p.altMax);
  }
  if (s.mode === "ENGAGED" || s.mode === "PAUSED") {
    climb = clamp(p.climbKp * (s.targetAlt - input.droneAlt), -1, 1);
  }

  return { state: s, output: { mode: s.mode, roll, pitch, yaw, climb, targetAlt: s.targetAlt, events } };
}
