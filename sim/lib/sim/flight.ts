// The drone in a physical world. Rapier (https://rapier.rs, Apache-2.0) is the physics engine: gravity, rigid bodies,
// collisions, friction. This file adds what is this drone's own: its body from the CAD (drone-body.json), four ducted
// rotors, air drag and wind, the battery, and a flight controller that does what ArduPilot does in LOITER, with the
// limits of firmware/ardupilot/params.parm. Nothing moves the drone except forces: the controller only sets four
// motor speeds.
//
// Frame: x right, y forward, z up, metres. Yaw 0 = nose along +y, positive = anticlockwise seen from above.
// Not modelled: sensor noise and drift (the controller knows its true position), flexing, the drone's own downwash
// coming back off walls.

import type RapierNS from "@dimforge/rapier3d-compat";
import type { MappingEvent, MappingOutput } from "../control/mapping.ts";
import BODY from "./drone-body.json" with { type: "json" };
import { BOXES, HOOP, HOOPS, ROOM, type Quat4, type Vec3 } from "./world.ts";

export interface Wind {
  speed: number;  // m/s, the mean at 1 m height
  toward: number; // degrees, where it blows to: 0 = away from you (+y), 90 = to the right
  gust: number;   // gusts, as a share of the mean speed (standard deviation)
}
export interface FlightParams {
  speed: number;      // LOIT_SPEED: horizontal speed at full stick, m/s
  accel: number;      // LOIT_ACC_MAX: m/s^2
  climbUp: number;    // PILOT_SPEED_UP: m/s
  climbDown: number;  // PILOT_SPEED_DN: m/s
  landSpeed: number;  // LAND_SPEED: m/s
  yawRate: number;    // deg/s at full twist
  angleMax: number;   // ANGLE_MAX: degrees
  payload: number;    // kg carried under the drone's centre
  battery_mAh: number;
  wind: Wind;
}
export const DEFAULT_FLIGHT: FlightParams = {
  speed: 2.5, accel: 2.5, climbUp: 1.5, climbDown: 1.0, landSpeed: 0.5, yawRate: 90, angleMax: 30, payload: 0,
  battery_mAh: 650, wind: { speed: 0, toward: 90, gust: 0.3 },
};

export const G = 9.80665;
const RHO = 1.225;           // air, kg/m^3
export const SUBSTEP = 1 / 400; // s: ArduPilot's main loop rate
const ROTOR_R = 0.038;       // 76 mm props
const DISC = Math.PI * 0.039 ** 2; // each 78 mm duct's opening, m^2
export const MASS = BODY.mass;

// Rotors: thrust = KT w^2, torque = KQ w^2. Estimates to be replaced by a thrust stand (spec/budgets.md):
const T_MAX = 0.300 * G;     // N per motor at a full 15.2 V: 300 g, the budget's conservative figure
const W_MAX = 3980;          // rad/s at that thrust: 38 000 rpm, about two thirds of 3800 KV x 15.2 V
const V_REF = 15.2;
const KT = T_MAX / W_MAX ** 2;
const MOTOR_EFF = 0.75;      // battery to shaft
const HOVER_W = 62;          // W: 57 to 67 in the budget
const W_HOVER = Math.sqrt((BODY.mass * G) / 4 / KT);
const KQ = (HOVER_W * MOTOR_EFF) / 4 / W_HOVER ** 3;
const MOTOR_TAU = 0.03;      // s, spin-up lag
const SPIN_MIN = 0.08;       // MOT_SPIN_MIN, of the top speed
const ELECTRONICS_A = 0.3;
const ARM_LEAN = Math.cos((25 * Math.PI) / 180); // ArduPilot will not arm leaning further

// Air drag. Body: 1/2 rho CdA v^2 with the outline's areas (x, y: duct walls + canopy and battery; z: the open frame).
const [FX, FY, FZ] = BODY.frame, [BX, BY, BZ] = BODY.battery;
const CDA: Vec3 = [1.1 * (FY * FZ + BY * BZ), 1.1 * (FX * FZ + BX * BZ), 1.1 * 0.4 * FX * FY];
// Ducts: the air they swallow has to be brought up to the drone's speed. A deep duct feels all of that momentum;
// these are shallow (23 mm), so part of it. An estimate, and the largest drag there is on a ducted drone.
const DUCT_SHARE = 0.6;

const FOOT = BODY.foot[2]; // the body's origin sits this far above the ground
const SPIN_AXIS_Z = BODY.rotors[0].at[2] + 0.00275; // blade plane

export interface Drone {
  pos: Vec3;          // the feet: z = 0 standing on the floor
  vel: Vec3;
  q: Quat4;           // body to world
  yaw: number;
  roll: number;       // rad, right side down
  pitch: number;      // rad, nose down (flying forward)
  armed: boolean;
  landing: boolean;
  rotor: number;      // rad, prop angle for the visuals
  throttle: number;   // 0..1, mean motor speed
  thrust: [number, number, number, number]; // N
  used_mAh: number;
  volts: number;
  amps: number;
  touching: boolean;
  crashed: boolean;   // motors off and lying on its side or back: it cannot take off
  air: Vec3;          // the wind at the drone, m/s
}

export type Notice = "crash" | "cannotArm" | "landed" | "empty" | "flat";

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const rot = (q: Quat4, v: Vec3): Vec3 => {
  const u: Vec3 = [q[1], q[2], q[3]], t = cross(u, v), s = cross(u, t);
  return [v[0] + 2 * (q[0] * t[0] + s[0]), v[1] + 2 * (q[0] * t[1] + s[1]), v[2] + 2 * (q[0] * t[2] + s[2])];
};
const conj = (q: Quat4): Quat4 => [q[0], -q[1], -q[2], -q[3]];
const mul = (a: Quat4, b: Quat4): Quat4 => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const xyz = (v: Vec3) => ({ x: v[0], y: v[1], z: v[2] });
const vec = (v: { x: number; y: number; z: number }): Vec3 => [v.x, v.y, v.z];
const quat = (q: { x: number; y: number; z: number; w: number }): Quat4 => [q.w, q.x, q.y, q.z];
const about = (axis: Vec3, a: number): Quat4 => [Math.cos(a / 2), axis[0] * Math.sin(a / 2), axis[1] * Math.sin(a / 2), axis[2] * Math.sin(a / 2)];
const xyzw = (q: Quat4) => ({ w: q[0], x: q[1], y: q[2], z: q[3] });

let R: typeof RapierNS | null = null;
/** Loads the physics engine (WebAssembly). Everything else here needs it. */
export async function initPhysics(): Promise<void> {
  if (R) return;
  const m = await import("@dimforge/rapier3d-compat");
  const api = (m.default ?? m) as typeof RapierNS;
  await api.init();
  R = api;
}
export const physicsReady = () => R !== null;

/** Tilt and rate gains, 1/s: a small quad's, slow enough for the motors' lag. */
const ATT_P = 7, RATE_P = 20, RATE_I = 15, YAW_P = 3, YAW_RATE_P = 6;
/** Velocity and position gains: LOITER's cascade. */
const VEL_P = 3, VEL_I = 1.5, POS_P = 1.2, CLIMB_P = 5, CLIMB_I = 4, ALT_P = 1.5;

export class FlightSim {
  drone: Drone;
  boxes: { pos: Vec3; q: Quat4 }[] = [];
  notices: Notice[] = [];
  readonly world: RapierNS.World;
  readonly body: RapierNS.RigidBody;
  private loose: RapierNS.RigidBody[] = [];
  private w = [0, 0, 0, 0];         // rotor speeds, rad/s
  private holdAt: Vec3 = [0, 0, 0]; // where the controller wants the drone
  private want: Vec3 = [0, 0, 0];   // and how fast, after the acceleration limits
  private velI: Vec3 = [0, 0, 0];
  private rateI: Vec3 = [0, 0, 0];
  private yawTo = 0;
  private gust: Vec3 = [0, 0, 0];
  private tumble = 0;
  private rest = 0;
  private payload = -1;
  private seed: number;
  private spare: number | null = null;

  constructor(seed = 1) {
    if (!R) throw new Error("call initPhysics() first");
    this.seed = seed;
    const world = (this.world = new R.World({ x: 0, y: 0, z: -G }));
    world.timestep = SUBSTEP;
    const [rx, ry, rz] = ROOM, t = 0.5;
    const wall = (hx: number, hy: number, hz: number, at: Vec3, friction = 0.4) =>
      world.createCollider(R!.ColliderDesc.cuboid(hx, hy, hz).setTranslation(...at).setFriction(friction).setRestitution(0.15));
    wall(rx + 1, ry + 1, t, [0, 0, -t], 0.8);
    wall(rx + 1, ry + 1, t, [0, 0, rz + t]);
    for (const s of [-1, 1]) {
      wall(t, ry + 1, rz, [s * (rx + t), 0, rz / 2]);
      wall(rx + 1, t, rz, [0, s * (ry + t), rz / 2]);
    }
    for (const h of HOOPS) this.addHoop(h.at, h.turn);
    for (const b of BOXES) {
      const body = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(...b.at).setRotation(xyzw(about([0, 0, 1], b.turn))));
      world.createCollider(R.ColliderDesc.cuboid(b.size[0] / 2, b.size[1] / 2, b.size[2] / 2).setMass(b.kg).setFriction(0.5).setRestitution(0.1), body);
      this.loose.push(body);
    }

    this.body = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(0, 0, FOOT).setCcdEnabled(true).setCanSleep(false));
    const part = (d: RapierNS.ColliderDesc, at: Vec3, friction = 0.4) =>
      world.createCollider(d.setTranslation(...at).setDensity(0).setFriction(friction).setRestitution(0.25), this.body);
    const upright = xyzw(about([1, 0, 0], Math.PI / 2)); // Rapier's cylinders stand along y
    for (const r of BODY.rotors) part(R.ColliderDesc.cylinder(FZ / 2, FX / 4).setRotation(upright), [r.at[0], r.at[1], FZ / 2]);
    part(R.ColliderDesc.cuboid(BX / 2, BY / 2, (BZ + 0.004) / 2), [BODY.batteryAt[0], BODY.batteryAt[1], BODY.batteryAt[2] + BZ / 2 - 0.002]);
    for (const f of BODY.feet) part(R.ColliderDesc.cylinder(FOOT / 2, BODY.foot[0] / 2).setRotation(upright), [f[0], f[1], f[2] - FOOT / 2], 0.9); // TPU
    this.drone = {
      pos: [0, 0, 0], vel: [0, 0, 0], q: [1, 0, 0, 0], yaw: 0, roll: 0, pitch: 0, armed: false, landing: false, rotor: 0, throttle: 0,
      thrust: [0, 0, 0, 0], used_mAh: 0, volts: 16.8, amps: 0, touching: true, crashed: false, air: [0, 0, 0],
    };
    this.setPayload(0);
    this.read();
  }

  private addHoop(at: Vec3, turn: number): void {
    const { radius, tube, post } = HOOP, n = 32, m = 8, v: number[] = [], idx: number[] = [];
    const q = about([0, 0, 1], turn);
    for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) {
      const a = (2 * Math.PI * i) / n, b = (2 * Math.PI * j) / m, r = radius + tube * Math.cos(b);
      const p = rot(q, [r * Math.cos(a), tube * Math.sin(b), r * Math.sin(a)]);
      v.push(p[0] + at[0], p[1] + at[1], p[2] + at[2]);
      const c = (x: number, y: number) => (x % n) * m + (y % m);
      idx.push(c(i, j), c(i + 1, j), c(i + 1, j + 1), c(i, j), c(i + 1, j + 1), c(i, j + 1));
    }
    this.world.createCollider(R!.ColliderDesc.trimesh(new Float32Array(v), new Uint32Array(idx)).setFriction(0.4).setRestitution(0.3));
    const h = at[2] - radius;
    this.world.createCollider(R!.ColliderDesc.cylinder(h / 2, post).setRotation(xyzw(about([1, 0, 0], Math.PI / 2))).setTranslation(at[0], at[1], h / 2));
  }

  /** The CAD's mass properties, plus a load hung under the centre as a 40 x 40 x 15 mm block. */
  private setPayload(kg: number): void {
    if (kg === this.payload) return;
    this.payload = kg;
    const m = BODY.mass + kg, zl = -0.0075, cz = (BODY.mass * BODY.com[2] + kg * zl) / m;
    const shift = BODY.mass * (BODY.com[2] - cz) ** 2 + kg * (zl - cz) ** 2, k = kg / 12;
    this.com = [BODY.com[0] * (BODY.mass / m), BODY.com[1] * (BODY.mass / m), cz];
    this.inertia = [
      BODY.inertia[0] + shift + k * (0.04 ** 2 + 0.015 ** 2), BODY.inertia[1] + shift + k * (0.04 ** 2 + 0.015 ** 2), BODY.inertia[2] + k * 2 * 0.04 ** 2];
    this.kg = m;
    this.body.setAdditionalMassProperties(m, xyz(this.com), xyz(this.inertia), { x: 0, y: 0, z: 0, w: 1 }, true);
    this.body.recomputeMassPropertiesFromColliders();
  }
  private com: Vec3 = [0, 0, 0];
  private inertia: Vec3 = [1, 1, 1];
  kg = 0;

  /** One-shot events from the mapping (they are the link board's MAVLink commands). */
  events(events: MappingEvent[]): void {
    const d = this.drone;
    for (const e of events) {
      if (e === "takeoff") {
        if (rot(d.q, [0, 0, 1])[2] < ARM_LEAN) { this.notices.push("cannotArm"); continue; }
        if (this.charge(this.capacity) === 0) { this.notices.push("flat"); continue; }
        d.armed = true;
        d.landing = false;
        this.holdAt = [...d.pos];
        this.want = [0, 0, 0];
        this.velI = [0, 0, 0];
        this.rateI = [0, 0, 0];
        this.yawTo = d.yaw;
        this.tumble = this.rest = 0;
      }
      if (e === "land") d.landing = true;
      if (e === "disarm") d.armed = d.landing = false;
    }
  }

  /** Advance by dt seconds (a multiple of SUBSTEP) under the mapping's latest command. */
  step(cmd: MappingOutput, dt: number, p: FlightParams = DEFAULT_FLIGHT): void {
    this.setPayload(p.payload);
    for (let i = Math.round(dt / SUBSTEP); i > 0; i--) this.substep(cmd, p);
  }

  private substep(cmd: MappingOutput, p: FlightParams): void {
    const d = this.drone, dt = SUBSTEP, b = this.body;
    // ---- motors: the controller asks for a thrust from each; they follow with a lag and as far as the battery lets them
    const top = (W_MAX * d.volts) / V_REF;
    const ask = d.armed ? this.control(cmd, p, KT * top * top) : [0, 0, 0, 0];
    let shaft = 0;
    for (let i = 0; i < 4; i++) {
      const goal = d.armed ? clamp(Math.sqrt(Math.max(0, ask[i]) / KT), SPIN_MIN * top, top) : 0;
      this.w[i] += (goal - this.w[i]) * (1 - Math.exp(-dt / (d.armed ? MOTOR_TAU : 0.15)));
      shaft += KQ * this.w[i] ** 3;
    }

    // ---- air
    const air = this.windAt(d.pos[2], p.wind, dt);
    const inv = conj(d.q), rel = rot(inv, [d.vel[0] - air[0], d.vel[1] - air[1], d.vel[2] - air[2]]);
    const up = rot(d.q, [0, 0, 1]);
    let f: Vec3 = [0, 0, 0], tq: Vec3 = [0, 0, 0], swallowed = 0;
    BODY.rotors.forEach((r, i) => {
      let T = KT * this.w[i] ** 2;
      swallowed += Math.sqrt(RHO * DISC * T); // kg/s through the duct
      // close to the floor the outflow is held back (Cheeseman and Bennett)
      const arm: Vec3 = [r.at[0] - this.com[0], r.at[1] - this.com[1], SPIN_AXIS_Z - this.com[2]];
      const h = Math.max(ROTOR_R * 0.6, d.pos[2] + FOOT + rot(d.q, [r.at[0], r.at[1], 0])[2]);
      if (up[2] > 0.7) T /= 1 - (ROTOR_R / (4 * h)) ** 2;
      d.thrust[i] = T;
      f[2] += T;
      tq = [tq[0] + arm[1] * T, tq[1] - arm[0] * T, tq[2] - r.spin * KQ * this.w[i] ** 2]; // the body turns against the prop
    });
    // the rotors are four gyroscopes: they resist being tipped (pairs cancel when all spin alike)
    const omega = rot(inv, vec(b.angvel()));
    const H = BODY.rotors.reduce((s, r, i) => s + r.spin * BODY.rotorInertia * this.w[i], 0);
    tq = [tq[0] - omega[1] * H, tq[1] + omega[0] * H, tq[2]];
    const speed = Math.hypot(...rel);
    f = f.map((v, i) => v - DUCT_SHARE * swallowed * rel[i] - 0.5 * RHO * CDA[i] * speed * rel[i]) as Vec3;
    // spinning in air
    tq = tq.map((v, i) => v - 2e-5 * omega[i]) as Vec3;

    b.resetForces(true);
    b.resetTorques(true);
    b.addForce(xyz(rot(d.q, f)), true);
    b.addTorque(xyz(rot(d.q, tq)), true);
    this.loose.forEach((o, i) => {
      o.resetForces(false);
      if (p.wind.speed === 0) return;
      const s = BOXES[i].size, v = o.linvel(), a = [air[0] - v.x, air[1] - v.y], n = Math.hypot(...a);
      const k = 0.5 * RHO * 1.1 * s[0] * s[2] * n;
      if (k * n > 0.05) o.addForce({ x: k * a[0], y: k * a[1], z: 0 }, true);
    });
    this.world.step();
    this.read();
    d.crashed = !d.armed && d.touching && rot(d.q, [0, 0, 1])[2] < ARM_LEAN;

    // ---- battery: 4 cells, 80 % usable, sagging under load
    const amps = (d.amps = shaft / MOTOR_EFF / d.volts + (d.armed ? ELECTRONICS_A : 0.15));
    d.used_mAh += (amps * dt * 1000) / 3.6 / 1000;
    this.capacity = p.battery_mAh;
    const soc = this.charge(p.battery_mAh);
    d.volts = 4 * (3.5 + 0.7 * soc) - amps * 0.03;
    if (soc === 0 && d.armed && !d.landing) { d.landing = true; this.notices.push("empty"); }

    const mean = (this.w[0] + this.w[1] + this.w[2] + this.w[3]) / 4;
    d.throttle = mean / W_MAX;
    d.rotor = (d.rotor + mean * 0.25 * dt) % (2 * Math.PI); // drawn slower than real, which only flickers
    if (d.armed) this.watch(up[2], p, dt);
  }

  private capacity = DEFAULT_FLIGHT.battery_mAh;
  /** What is left of the usable 80 %, 0 to 1. */
  private charge(mAh: number): number {
    return clamp(1 - this.drone.used_mAh / (mAh * 0.8), 0, 1);
  }

  /** ArduPilot's land detector and crash check. */
  private watch(upright: number, p: FlightParams, dt: number): void {
    const d = this.drone;
    this.rest = d.landing && d.touching && Math.hypot(...d.vel) < 0.08 ? this.rest + dt : 0;
    if (this.rest > 0.4) {
      d.armed = d.landing = false;
      this.notices.push("landed");
      return;
    }
    // leaning far past anything it would ask for, for 1 s: it is on its side or tumbling
    this.tumble = upright < Math.cos(((p.angleMax + 30) * Math.PI) / 180) ? this.tumble + dt : 0;
    if (this.tumble > 1) {
      d.armed = d.landing = false;
      this.notices.push("crash");
    }
  }

  /** The LOITER cascade: position, velocity, lean, turn rate, then one thrust per motor (N). */
  private control(cmd: MappingOutput, p: FlightParams, tMax: number): number[] {
    const d = this.drone, dt = SUBSTEP;
    const flying = (cmd.mode === "ENGAGED" || cmd.mode === "PAUSED") && !d.landing;
    const sp = flying ? p.speed : 0, c = Math.cos(this.yawTo), s = Math.sin(this.yawTo);
    if (flying) this.yawTo -= cmd.yaw * ((p.yawRate * Math.PI) / 180) * dt;
    // the wanted velocity changes no faster than the limits, and the wanted position runs along with it
    const goal: Vec3 = [(cmd.roll * c - cmd.pitch * s) * sp, (cmd.roll * s + cmd.pitch * c) * sp,
      d.landing ? -p.landSpeed : flying ? cmd.climb * (cmd.climb > 0 ? p.climbUp : p.climbDown) : 0];
    const dx = goal[0] - this.want[0], dy = goal[1] - this.want[1], n = Math.hypot(dx, dy), k = n > p.accel * dt ? (p.accel * dt) / n : 1;
    const dz = clamp(goal[2] - this.want[2], -4 * dt, 4 * dt);
    const ahead: Vec3 = [(dx * k) / dt, (dy * k) / dt, dz / dt];
    this.want = [this.want[0] + dx * k, this.want[1] + dy * k, this.want[2] + dz];
    for (let i = 0; i < 3; i++) {
      this.holdAt[i] += this.want[i] * dt;
      this.holdAt[i] = clamp(this.holdAt[i], d.pos[i] - 0.5, d.pos[i] + 0.5); // do not wind up against a wall
    }
    const err = [0, 1, 2].map((i) => this.want[i] + (i < 2 ? POS_P : ALT_P) * (this.holdAt[i] - d.pos[i]) - d.vel[i]);
    const grounded = d.touching && d.pos[2] < 0.01;
    const lim = [5, 5, 6];
    for (let i = 0; i < 3; i++) this.velI[i] = grounded && i < 2 ? 0 : clamp(this.velI[i] + (i < 2 ? VEL_I : CLIMB_I) * err[i] * dt, -lim[i], lim[i]);
    let ax = ahead[0] + VEL_P * err[0] + this.velI[0], ay = ahead[1] + VEL_P * err[1] + this.velI[1];
    const az = Math.max(1, G + ahead[2] + CLIMB_P * err[2] + this.velI[2]);
    const lean = Math.tan((p.angleMax * Math.PI) / 180) * G, a = Math.hypot(ax, ay);
    if (a > lean) { ax *= lean / a; ay *= lean / a; }

    // lean so that the thrust points along the wanted acceleration
    const len = Math.hypot(ax, ay, az), z: Vec3 = [ax / len, ay / len, az / len];
    const up = rot(d.q, [0, 0, 1]);
    const total = clamp((this.kg * az) / Math.max(0.5, up[2]), 0, 4 * tMax * 0.9);
    // tilt error in the body frame: the turn that brings body z onto z
    const zb = rot(conj(d.q), z), sin = Math.hypot(zb[0], zb[1]), ang = Math.atan2(sin, zb[2]), g = sin > 1e-6 ? ang / sin : 0;
    let yaw = this.yawTo - d.yaw;
    yaw = Math.atan2(Math.sin(yaw), Math.cos(yaw));
    const rate = rot(conj(d.q), vec(this.body.angvel()));
    const e: Vec3 = [
      clamp(-ATT_P * zb[1] * g, -6, 6) - rate[0], clamp(ATT_P * zb[0] * g, -6, 6) - rate[1],
      clamp(YAW_P * yaw, -2, 2) - (flying ? cmd.yaw * ((p.yawRate * Math.PI) / 180) : 0) - rate[2]];
    for (let i = 0; i < 3; i++) this.rateI[i] = grounded ? 0 : clamp(this.rateI[i] + RATE_I * e[i] * dt, -20, 20);
    const t = e.map((v, i) => this.inertia[i] * ((i < 2 ? RATE_P : YAW_RATE_P) * v + this.rateI[i]));

    // the mixer: tipping comes first, then lift, then turning
    const arm = BODY.rotors[0].at[0], lift = total / 4;
    const tip = BODY.rotors.map((r) => (Math.sign(r.at[1]) * t[0] - Math.sign(r.at[0]) * t[1]) / (4 * arm));
    const most = Math.max(...tip.map(Math.abs)), room = Math.max(0.02, Math.min(lift, tMax - lift)), share = most > room ? room / most : 1;
    const spare = Math.max(0, room - most * share), yawT = clamp((t[2] * KT) / KQ / 4, -spare, spare);
    return BODY.rotors.map((r, i) => clamp(lift + tip[i] * share - r.spin * yawT, 0, tMax));
  }

  /** Mean wind, weaker near the floor (1/7 power law), with gusts that come and go over about a second. */
  private windAt(z: number, w: Wind, dt: number): Vec3 {
    const height = clamp(Math.max(z, 0.02), 0.02, 3) ** (1 / 7), a = (w.toward * Math.PI) / 180, tau = 0.8;
    const k = Math.exp(-dt / tau), sd = w.speed * w.gust * Math.sqrt(1 - k * k);
    for (let i = 0; i < 3; i++) this.gust[i] = this.gust[i] * k + (i < 2 ? 1 : 0.4) * sd * this.normal();
    if (w.speed === 0) this.gust = [0, 0, 0];
    return (this.drone.air = [
      (w.speed * Math.sin(a) + this.gust[0]) * height, (w.speed * Math.cos(a) + this.gust[1]) * height, this.gust[2] * height]);
  }

  private normal(): number {
    if (this.spare !== null) { const v = this.spare; this.spare = null; return v; }
    const u = () => { // mulberry32: the same seed gives the same weather
      this.seed = (this.seed + 0x6d2b79f5) | 0;
      let t = Math.imul(this.seed ^ (this.seed >>> 15), 1 | this.seed);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    const r = Math.sqrt(-2 * Math.log(u() + 1e-12)), a = 2 * Math.PI * u();
    this.spare = r * Math.sin(a);
    return r * Math.cos(a);
  }

  private read(): void {
    const d = this.drone, b = this.body, t = b.translation(), q = quat(b.rotation());
    d.q = q;
    d.pos = [t.x, t.y, t.z - FOOT];
    d.vel = vec(b.linvel());
    const f = rot(q, [0, 1, 0]), r = rot(q, [1, 0, 0]);
    d.yaw = Math.atan2(-f[0], f[1]);
    d.pitch = -Math.asin(clamp(f[2], -1, 1));
    d.roll = -Math.asin(clamp(r[2], -1, 1));
    d.touching = false;
    for (let i = 0; i < b.numColliders() && !d.touching; i++)
      this.world.contactPairsWith(b.collider(i), (o) => { this.world.contactPair(b.collider(i), o, (m) => { if (m.numContacts() > 0) d.touching = true; }); });
    this.boxes = this.loose.map((o) => ({ pos: vec(o.translation()), q: quat(o.rotation()) }));
  }

  free(): void {
    this.world.free();
  }
}
