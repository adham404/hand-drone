// A drone flying the way ArduPilot LOITER flies it with optical flow: sticks are horizontal velocity, throttle is
// climb rate, centred sticks hold position and height. Numbers default to ArduPilot's own parameter defaults
// (LOIT_SPEED, LOIT_ACC_MAX, PILOT_SPEED_UP/DN, ACRO_Y_RATE) scaled for a small indoor drone, and to this
// drone's budget (spec/budgets.md). Frame: x right, y forward, z up, metres (the CAD frame).

import type { MappingEvent, MappingOutput } from "../control/mapping.ts";

export interface FlightParams {
  speed: number;        // LOIT_SPEED: horizontal speed at full stick, m/s
  accel: number;        // LOIT_ACC_MAX: m/s^2
  climbUp: number;      // PILOT_SPEED_UP: m/s
  climbDown: number;    // PILOT_SPEED_DN: m/s
  landSpeed: number;    // LAND_SPEED: m/s
  yawRate: number;      // deg/s at full twist
  drag: number;         // 1/s, linear drag that tilts the drone at speed
  mass: number;         // kg (spec/budgets.md)
  battery_mAh: number;
  hoverAmps: number;    // spec/budgets.md
  wind: [number, number]; // m/s, steady wind the loiter controller leans into
  room: [number, number, number]; // half-width x, half-depth y, ceiling z (m); walls stop the drone
}

export const DEFAULT_FLIGHT: FlightParams = {
  speed: 2.5, accel: 2.5, climbUp: 1.5, climbDown: 1.0, landSpeed: 0.5, yawRate: 90, drag: 0.35,
  mass: 0.204, battery_mAh: 650, hoverAmps: 4.4, wind: [0, 0], room: [4, 4, 3],
};

const G = 9.81;

export interface Drone {
  pos: [number, number, number];
  vel: [number, number, number];
  yaw: number;          // rad, 0 = nose along +y, positive = counter-clockwise seen from above
  roll: number;         // rad, visual attitude
  pitch: number;
  armed: boolean;
  landing: boolean;
  rotor: number;        // rad, prop angle for the visuals
  throttle: number;     // 0..1, for sound and the HUD
  used_mAh: number;
  volts: number;
  crashed: boolean;
}

export function newDrone(): Drone {
  return { pos: [0, 0, 0], vel: [0, 0, 0], yaw: 0, roll: 0, pitch: 0, armed: false, landing: false, rotor: 0,
    throttle: 0, used_mAh: 0, volts: 16.8, crashed: false };
}

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));

/** Apply one-shot events from the mapping (they are the link board's MAVLink commands). */
export function applyEvents(d: Drone, events: MappingEvent[]): void {
  for (const e of events) {
    if (e === "takeoff") { d.armed = true; d.landing = false; d.crashed = false; }
    if (e === "land") d.landing = true;
    if (e === "disarm") { d.armed = false; d.landing = false; }
  }
}

/** Advance the drone by dt seconds under the mapping's latest command. */
export function stepFlight(d: Drone, cmd: MappingOutput, dt: number, p: FlightParams = DEFAULT_FLIGHT): void {
  const [vx, vy, vz] = d.vel;
  let ax = 0, ay = 0, az = 0;
  const onGround = d.pos[2] <= 0.0005;

  if (d.armed) {
    // desired velocity in the drone's frame (pitch = forward, roll = right), turned into the world
    const fwd: [number, number] = [-Math.sin(d.yaw), Math.cos(d.yaw)];
    const right: [number, number] = [Math.cos(d.yaw), Math.sin(d.yaw)];
    const flying = cmd.mode === "ENGAGED" || cmd.mode === "PAUSED";
    const sp = flying ? p.speed : 0;
    const dvx = (cmd.pitch * fwd[0] + cmd.roll * right[0]) * sp;
    const dvy = (cmd.pitch * fwd[1] + cmd.roll * right[1]) * sp;
    let dvz = cmd.climb >= 0 ? cmd.climb * p.climbUp : cmd.climb * p.climbDown;
    if (d.landing) dvz = -p.landSpeed;
    if (!flying && !d.landing) dvz = 0;
    // a velocity loop with an acceleration limit, as LOITER's
    const k = 3.0;
    let hx = (dvx - vx) * k, hy = (dvy - vy) * k;
    const hn = Math.hypot(hx, hy);
    if (hn > p.accel) { hx *= p.accel / hn; hy *= p.accel / hn; }
    ax = hx; ay = hy;
    az = clamp((dvz - vz) * 4.0, -4, 4);
    d.yaw += -cmd.yaw * (p.yawRate * Math.PI / 180) * dt * (flying ? 1 : 0);
    // land: disarm on the ground (ArduPilot's land detector)
    if (d.landing && onGround) { d.armed = false; d.landing = false; }
  } else {
    az = onGround ? 0 : -G; // unpowered: it falls
  }

  // wind pushes against drag; the velocity loop leans into it
  ax += (p.wind[0] - vx) * p.drag * (d.armed ? 0.3 : 1);
  ay += (p.wind[1] - vy) * p.drag * (d.armed ? 0.3 : 1);

  d.vel = [vx + ax * dt, vy + ay * dt, vz + az * dt];
  d.pos = [d.pos[0] + d.vel[0] * dt, d.pos[1] + d.vel[1] * dt, d.pos[2] + d.vel[2] * dt];

  // ground and room
  if (d.pos[2] <= 0) {
    if (d.vel[2] < -3) d.crashed = true;
    d.pos[2] = 0;
    d.vel = d.armed && az > 0 ? [d.vel[0], d.vel[1], Math.max(0, d.vel[2])] : [0, 0, 0];
  }
  const [rx, ry, rz] = p.room;
  for (const [i, lim] of [[0, rx], [1, ry]] as const) {
    if (Math.abs(d.pos[i]) > lim) { d.pos[i] = Math.sign(d.pos[i]) * lim; d.vel[i] = 0; }
  }
  if (d.pos[2] > rz) { d.pos[2] = rz; d.vel[2] = Math.min(0, d.vel[2]); }

  // visual attitude: the tilt that makes the horizontal acceleration (plus holding speed against drag)
  const fwd: [number, number] = [-Math.sin(d.yaw), Math.cos(d.yaw)];
  const right: [number, number] = [Math.cos(d.yaw), Math.sin(d.yaw)];
  const hxw = ax + p.drag * d.vel[0], hyw = ay + p.drag * d.vel[1];
  const aF = hxw * fwd[0] + hyw * fwd[1], aR = hxw * right[0] + hyw * right[1];
  const tp = d.armed && !onGround ? Math.atan2(aF, G) : 0;
  const tr = d.armed && !onGround ? Math.atan2(aR, G) : 0;
  const a = 1 - Math.exp(-dt * 12);
  d.pitch += (tp - d.pitch) * a;
  d.roll += (tr - d.roll) * a;

  // thrust, props and battery
  const thrustRatio = d.armed ? clamp((G + az) / G / Math.cos(Math.hypot(d.pitch, d.roll)), 0.1, 6) : 0;
  d.throttle = d.armed ? clamp(0.17 * thrustRatio, 0.05, 1) : 0;
  d.rotor += (d.armed ? 120 + 900 * d.throttle : 0) * dt;
  const amps = d.armed ? p.hoverAmps * Math.pow(thrustRatio, 1.5) + 0.3 : 0.15;
  d.used_mAh += (amps * dt * 1000) / 3600;
  const soc = clamp(1 - d.used_mAh / (p.battery_mAh * 0.8), 0, 1);
  d.volts = 4 * (3.5 + 0.7 * soc) - amps * 0.03;
}
