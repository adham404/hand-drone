"use client";
// The band as the CAD built it, turned by the hand orientation the mapping sees: what you would see looking at
// the back of your own hand. IMU world frame: x forward, y left, z up.

import { Canvas, useFrame } from "@react-three/fiber";
import { Suspense, useRef } from "react";
import { Quaternion, type Group } from "three";
import type { Engine } from "@/lib/engine";
import { CadAssembly, type PlacementTable } from "./CadAssembly";

// band frame (x across the hand, y toward the fingers, z up) -> hand frame (x fingers, y left, z up): -90 deg about z
const BAND_IN_HAND = new Quaternion().setFromAxisAngle({ x: 0, y: 0, z: 1 } as never, -Math.PI / 2);

function Band({ engine, table }: { engine: Engine; table: PlacementTable }) {
  const g = useRef<Group>(null);
  const q = new Quaternion();
  useFrame(() => {
    const [w, x, y, z] = engine.input().q;
    q.set(x, y, z, w).multiply(BAND_IN_HAND);
    g.current?.quaternion.slerp(q, 0.5);
  });
  return (
    <group ref={g}>
      {/* centre the band on its own middle (its origin is under the PCB, on the floor) */}
      <group position={[0, -0.002, -0.007]}>
        <CadAssembly table={{ ...table, parts: table.parts.filter((p) => p.id !== "lid" && p.id !== "button") }} />
      </group>
    </group>
  );
}

export default function BandView({ engine, table }: { engine: Engine; table: PlacementTable | null }) {
  return (
    <Canvas camera={{ fov: 35, position: [-0.1, 0.065, 0], near: 0.005, far: 5 }}
      onCreated={({ camera }) => camera.lookAt(0, 0, 0)}>
      <hemisphereLight args={["#ffffff", "#334", 1.1]} />
      <directionalLight position={[-1, 2, 1]} intensity={1.4} />
      <group rotation={[-Math.PI / 2, 0, 0]}>
        <Suspense fallback={null}>{table && <Band engine={engine} table={table} />}</Suspense>
      </group>
    </Canvas>
  );
}
