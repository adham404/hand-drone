"use client";
// Draws an assembly exactly as the CAD placed it: hardware/cad/export/<name>-placements.json lists each part's
// GLB (exported by SolidCraft or KiCad), its position in mm and its turn about z. Everything here is in the CAD
// frame (x right, y forward, z up, metres); the parent turns that frame into three.js's y-up.

import { useGLTF } from "@react-three/drei";
import { useMemo, useRef, type MutableRefObject } from "react";
import type { Group, Object3D } from "three";
import { asset } from "@/lib/assets";

export interface Placement { id: string; part: string; at: [number, number, number]; rz: number; glb: string; spin?: "CW" | "CCW" }
export interface PlacementTable { assembly: string; parts: Placement[] }

function Part({ p, explode, registerProp }: { p: Placement; explode: number; registerProp?: (o: Object3D, spin: 1 | -1) => void }) {
  const { scene } = useGLTF(asset(`/models/${p.glb}`));
  const obj = useMemo(() => scene.clone(true), [scene]);
  const z = (p.at[2] / 1000) * (1 + explode) + (p.id.startsWith("prop") ? explode * 0.03 : 0);
  return (
    <group position={[p.at[0] / 1000 * (1 + explode * 0.4), p.at[1] / 1000 * (1 + explode * 0.4), z]} rotation={[0, 0, (p.rz * Math.PI) / 180]}>
      <group ref={(g) => { if (g && p.spin && registerProp) registerProp(g, p.spin === "CCW" ? 1 : -1); }}>
        {/* the GLB turns its own z-up model into y-up; undo that inside this z-up frame */}
        <primitive object={obj} rotation={[Math.PI / 2, 0, 0]} />
      </group>
    </group>
  );
}

export function CadAssembly({ table, explode = 0, props }: {
  table: PlacementTable;
  explode?: number;
  props?: MutableRefObject<{ obj: Object3D; spin: 1 | -1 }[]>;
}) {
  const group = useRef<Group>(null);
  return (
    <group ref={group}>
      {table.parts.map((p) => (
        <Part key={p.id} p={p} explode={explode}
          registerProp={props ? (o, spin) => { if (!props.current.some((x) => x.obj === o)) props.current.push({ obj: o, spin }); } : undefined} />
      ))}
    </group>
  );
}

export async function loadTable(name: string): Promise<PlacementTable> {
  const r = await fetch(asset(`/models/${name}-placements.json`));
  if (!r.ok) throw new Error(`no placements for ${name}`);
  return r.json();
}
