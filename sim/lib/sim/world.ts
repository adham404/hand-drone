// The flying cage, shared by the physics (flight.ts) and the picture (components/Scene.tsx).
// Frame: x right, y forward, z up, metres (the CAD frame).

export type Vec3 = [number, number, number];
export type Quat4 = [number, number, number, number]; // w, x, y, z

/** Half-width x, half-depth y, ceiling. The sides and top are netting: wind passes, the drone does not. */
export const ROOM: Vec3 = [4, 4, 3];

export interface Hoop { at: Vec3; turn: number }
export const HOOP = { radius: 0.35, tube: 0.02, post: 0.012 };
export const HOOPS: Hoop[] = [
  { at: [0, 2.2, 1.0], turn: 0 }, { at: [-2.2, 0.5, 1.4], turn: Math.PI / 3 }, { at: [2.0, -1.5, 0.8], turn: (2 * Math.PI) / 3 },
];

/** Loose cardboard boxes: they can be knocked over, landed on and, in a strong wind, blown along. */
export interface Box { size: Vec3; at: Vec3; turn: number; kg: number }
export const BOXES: Box[] = [
  { size: [0.4, 0.4, 0.3], at: [1.3, 1.3, 0.15], turn: 0.3, kg: 0.35 },
  { size: [0.25, 0.25, 0.25], at: [1.33, 1.3, 0.425], turn: 0.7, kg: 0.12 },
  { size: [0.3, 0.3, 0.3], at: [-1.5, 2.3, 0.15], turn: -0.4, kg: 0.18 },
];
