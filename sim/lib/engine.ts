// The simulator's core, independent of React: input -> control mapping -> flight, at 100 Hz like the band.

import { DEFAULT_PARAMS, initialState, step, type MappingEvent, type MappingOutput, type MappingState,
  type Params, type Quat } from "./control/mapping.ts";
import { DEFAULT_FLIGHT, FlightSim, initPhysics, physicsReady, type Drone, type FlightParams, type Notice } from "./sim/flight.ts";
import { DEFAULT_IMU_OPTIONS, VirtualImu, keyboardQuat, PALM_UP } from "./input/virtualImu.ts";
import type { RawSample } from "./input/serialBand.ts";

export type Source = "keyboard" | "camera" | "band";
export const DT = 0.01;

export interface LogEntry { t: number; text: string; kind: MappingEvent | "info" }

const EVENT_TEXT: Record<MappingEvent, string> = {
  takeoff: "Take-off", engage: "Engaged: the drone follows your hand", pause: "Paused: hovering",
  land: "Landing", disarm: "Emergency stop: motors off",
  setup: "Setting forward: hold your hand as you will fly", setupReady: "Now tilt it forward and hold",
  setupDone: "Forward is set", setupFail: "Forward not set: double-press to try again",
};

const NOTICE_TEXT: Record<Notice, string> = {
  crash: "Crashed: motors stopped by the crash check", cannotArm: "Cannot take off lying on its side: press Reset",
  landed: "Landed", empty: "Battery empty: landing", flat: "Battery empty: press Reset for a full one",
};

/** What the page shows before the physics engine has loaded: the drone standing on its pad. */
const PARKED: Drone = {
  pos: [0, 0, 0], vel: [0, 0, 0], q: [1, 0, 0, 0], yaw: 0, roll: 0, pitch: 0, armed: false, landing: false, rotor: 0, throttle: 0,
  thrust: [0, 0, 0, 0], used_mAh: 0, volts: 16.8, amps: 0, touching: true, crashed: false, air: [0, 0, 0],
};

export class Engine {
  source: Source = "keyboard";
  params: Params = { ...DEFAULT_PARAMS };
  /** full tilt for the camera: a bare hand tilts 35 to 45 degrees without trying, which would always be full speed */
  cameraTiltMax = 45;
  flight: FlightParams = { ...DEFAULT_FLIGHT, wind: { ...DEFAULT_FLIGHT.wind } };
  map: MappingState = initialState();
  /** null until the physics engine has loaded (see load) */
  sim: FlightSim | null = physicsReady() ? new FlightSim() : null;
  out: MappingOutput = { mode: "LANDED", roll: 0, pitch: 0, yaw: 0, climb: 0, targetAlt: 0, events: [] };
  imu = new VirtualImu({ ...DEFAULT_IMU_OPTIONS });
  t = 0;
  private acc = 0;
  log: LogEntry[] = [];
  onEvent: ((e: MappingEvent) => void) | null = null;
  paused = false;

  // inputs
  button = false; // Space or the on-screen button: the band's button
  kb = { keys: new Set<string>(), pitch: 0, roll: 0, yaw: 0, h: 0, palmUp: false };
  /** which way is forward for the band's wearer, from the fingers (rad); learned by a double press while landed */
  bandForward = 0;
  band: { sample: RawSample | null; at: number } = { sample: null, at: -Infinity };

  get drone(): Drone { return this.sim?.drone ?? PARKED; }

  async load(): Promise<void> {
    await initPhysics();
    this.sim ??= new FlightSim(Math.floor(Math.random() * 1e9)); // new weather on every visit
  }

  /** The hand signal the mapping sees this tick, from the selected source. */
  input(): { q: Quat; h: number; button: boolean; present: boolean } {
    if (this.source === "camera") {
      const r = this.imu.read(this.t);
      return { ...r, button: this.button };
    }
    if (this.source === "band") {
      const fresh = this.band.sample && this.t - this.band.at < 0.3;
      if (!fresh) return { q: PALM_UP, h: 0, button: false, present: false };
      const s = this.band.sample!;
      return { q: s.q, h: s.h, button: s.button || this.button, present: true };
    }
    const k = this.kb;
    return { q: keyboardQuat(k.pitch, k.roll, k.yaw, k.palmUp), h: k.h, button: this.button, present: true };
  }

  /** The mapping's settings for the selected source. */
  activeParams(): Params {
    if (this.source === "band") return this.params;
    // the camera sees which way the screen is and the keyboard's hand points straight: nothing to learn
    const p = { ...this.params, forwardSetup: 0 };
    return this.source === "camera" ? { ...p, tiltMaxDeg: this.cameraTiltMax } : p;
  }

  bandSample(s: RawSample): void {
    this.band = { sample: s, at: this.t };
  }

  private keyboardHand(dt: number): void {
    const k = this.kb, on = (c: string) => (k.keys.has(c) ? 1 : 0);
    const ease = (cur: number, target: number, rate: number) => {
      const d = target - cur, m = rate * dt;
      return Math.abs(d) < m ? target : cur + Math.sign(d) * m;
    };
    k.pitch = ease(k.pitch, 28 * (on("KeyW") - on("KeyS")), 180);
    k.roll = ease(k.roll, 28 * (on("KeyD") - on("KeyA")), 180);
    k.yaw = ease(k.yaw, 32 * (on("KeyQ") - on("KeyE")), 180);
    k.h += 0.12 * (on("KeyR") - on("KeyF")) * dt;
  }

  /** Advance real time; runs whole 10 ms ticks. */
  advance(seconds: number): void {
    const sim = this.sim;
    if (this.paused || !sim) return;
    this.acc = Math.min(this.acc + seconds, 0.25);
    while (this.acc >= DT) {
      this.acc -= DT;
      this.keyboardHand(DT);
      const inp = this.input();
      if (this.source === "band") this.map.forward = this.bandForward;
      else Object.assign(this.map, { forward: 0, setup: null });
      const r = step(this.map, { t: this.t, q: inp.q, h: inp.h, button: inp.button, droneAlt: this.drone.pos[2] }, this.activeParams());
      this.map = r.state;
      if (this.source === "band") this.bandForward = this.map.forward;
      if (this.source !== "camera" || this.map.mode !== "ENGAGED") this.imu.neutral = null;
      else if (r.output.events.includes("engage")) {
        this.imu.neutral = this.map.q0;
        this.map = { ...this.map, q0: [1, 0, 0, 0] };
      }
      this.out = r.output;
      sim.events(r.output.events);
      for (const e of r.output.events) {
        this.log.unshift({ t: this.t, text: EVENT_TEXT[e], kind: e });
        this.onEvent?.(e);
      }
      // the land detector and the crash check stop the motors by themselves: keep the mapping's state in step
      if (!this.drone.armed && this.map.mode !== "LANDED") {
        this.map = { ...this.map, mode: "LANDED", targetAlt: 0, q0: null };
      }
      sim.step(this.out, DT, this.flight);
      for (const n of sim.notices.splice(0)) this.log.unshift({ t: this.t, text: NOTICE_TEXT[n], kind: "info" });
      this.t += DT;
    }
    if (this.log.length > 8) this.log.length = 8;
  }

  reset(): void {
    this.map = initialState();
    if (this.sim) {
      this.sim.free();
      this.sim = new FlightSim(Math.floor(Math.random() * 1e9));
    }
    this.imu.neutral = null;
    this.log = [{ t: this.t, text: "Reset", kind: "info" }];
    this.kb.h = 0;
  }
}
