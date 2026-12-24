// "Record 10 s": saves what the tracker saw and what the simulator made of it, for tuning against real hands.
// Hand points and numbers only: no picture is stored, and the file stays on this computer.

import type { Engine } from "../engine.ts";
import type { HandFrame, Landmark } from "./virtualImu.ts";

export const RECORD_SECONDS = 10;

const points = (l: Landmark[]) => l.map((p) => [p.x, p.y, p.z].map((v) => +v.toFixed(5)));

export class HandRecorder {
  frames: unknown[] = [];
  private start: number | null = null;

  /** Add one camera result (null: no hand seen). Returns true once the recording is complete. */
  add(time: number, f: HandFrame | null, e: Engine): boolean {
    this.start ??= time;
    const o = e.out, r = (v: number) => +v.toFixed(4);
    this.frames.push({
      t: r(time - this.start),
      hand: f && { label: f.label, score: r(f.score ?? 0), aspect: r(f.aspect), image: points(f.image) },
      used: { hand: e.imu.hand, q: e.imu.q.map(r), h: r(e.imu.h), neutral: e.imu.neutral?.map(r) ?? null },
      command: { mode: o.mode, pitch: r(o.pitch), roll: r(o.roll), yaw: r(o.yaw), climb: r(o.climb), targetAlt: r(o.targetAlt) },
    });
    return time - this.start >= RECORD_SECONDS;
  }

  json(e: Engine): string {
    return JSON.stringify({ format: "hand-drone-recording", version: 3, options: e.imu.opts, params: e.activeParams(), frames: this.frames });
  }
}
