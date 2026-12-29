"use client";
// The flying room. The world is built in the CAD frame (x right, y forward, z up, metres) inside one group
// turned to three.js's y-up, so the drone and its placements need no conversion.

import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { ContactShadows, Grid, OrbitControls } from "@react-three/drei";
import { Suspense, useEffect, useMemo, useRef } from "react";
import { Vector3, type Group, type LineSegments, type Object3D } from "three";
import type { Engine } from "@/lib/engine";
import { BOXES, HOOP, HOOPS, ROOM } from "@/lib/sim/world";
import { CadAssembly, type PlacementTable } from "./CadAssembly";

export type View = "pilot" | "chase" | "inspect";

const FOOT = 0.006; // the TPU feet reach 6 mm under the frame's origin

function Drone({ engine, table, explode, view, onReady }: { engine: Engine; table: PlacementTable; explode: number; view: View; onReady: () => void }) {
  // Suspense mounts this only once every part has loaded, and the flight loop below starts with it.
  useEffect(onReady, [onReady]);
  const body = useRef<Group>(null);
  const props = useRef<{ obj: Object3D; spin: 1 | -1 }[]>([]);
  const { camera } = useThree();
  const target = useRef(new Vector3());
  const lastView = useRef<View | null>(null);

  useFrame((_, delta) => {
    if (view !== "inspect") engine.advance(delta);
    const d = engine.drone;
    const g = body.current;
    if (!g) return;
    if (view === "inspect") {
      g.position.set(0, 0, 0.5);
      g.rotation.set(0, 0, 0);
      if (lastView.current !== "inspect") {
        camera.position.set(0.26, 0.68, 0.3); // three.js frame: close above and to the side
        camera.lookAt(0, 0.5, 0);
      }
    } else {
      g.position.set(d.pos[0], d.pos[1], d.pos[2] + FOOT);
      g.quaternion.set(d.q[1], d.q[2], d.q[3], d.q[0]);
    }
    lastView.current = view;
    for (const p of props.current) p.obj.rotation.z = d.rotor * p.spin;

    // camera, in three.js coordinates: CAD (x, y, z) -> (x, z, -y)
    const pos = new Vector3(g.position.x, g.position.z, -g.position.y);
    if (view === "pilot") {
      camera.position.lerp(new Vector3(0, 1.45, 1.9), 0.1); // standing 1.9 m behind the pad, eyes at 1.45 m
      target.current.lerp(pos, 0.15);
      camera.lookAt(target.current);
    } else if (view === "chase") {
      const back = new Vector3(Math.sin(d.yaw) * 0.9, 0.45, Math.cos(d.yaw) * 0.9);
      camera.position.lerp(pos.clone().add(back), 0.08);
      target.current.lerp(pos, 0.2);
      camera.lookAt(target.current);
    }
  });

  return (
    <group ref={body}>
      <CadAssembly table={table} explode={view === "inspect" ? explode : 0} props={props} />
    </group>
  );
}

/** The loose boxes, wherever the physics has them. */
function Boxes({ engine }: { engine: Engine }) {
  const refs = useRef<(Group | null)[]>([]);
  useFrame(() => engine.sim?.boxes.forEach((b, i) => {
    refs.current[i]?.position.set(...b.pos);
    refs.current[i]?.quaternion.set(b.q[1], b.q[2], b.q[3], b.q[0]);
  }));
  return BOXES.map((b, i) => (
    <group key={i} ref={(g) => { refs.current[i] = g; }} position={b.at} rotation={[0, 0, b.turn]}>
      <mesh castShadow receiveShadow>
        <boxGeometry args={b.size} />
        <meshStandardMaterial color="#a57c4f" roughness={0.9} />
      </mesh>
      <mesh>
        <boxGeometry args={[b.size[0] + 0.002, 0.05, b.size[2] + 0.002]} />
        <meshStandardMaterial color="#c9a877" roughness={0.6} />
      </mesh>
    </group>
  ));
}

const STREAKS = 320;
/** Wind made visible: streaks carried by the same air the physics pushes the drone with, longer when it blows harder. */
function WindStreaks({ engine }: { engine: Engine }) {
  const lines = useRef<LineSegments>(null);
  const at = useMemo(() => Array.from({ length: STREAKS }, () => ROOM.map((r, i) => (i < 2 ? (Math.random() * 2 - 1) * r : Math.random() * r))), []);
  const points = useMemo(() => new Float32Array(STREAKS * 6), []);
  useFrame((_, delta) => {
    const l = lines.current;
    if (!l) return;
    l.visible = engine.flight.wind.speed > 0;
    if (!l.visible) return;
    const air = engine.drone.air, dt = Math.min(delta, 0.05);
    at.forEach((p, k) => {
      for (let i = 0; i < 3; i++) {
        p[i] += air[i] * dt;
        const lo = i < 2 ? -ROOM[i] : 0, span = ROOM[i] - lo;
        if (p[i] < lo || p[i] > ROOM[i]) p[i] = lo + (((p[i] - lo) % span) + span) % span;
        points[k * 6 + i] = p[i];
        points[k * 6 + 3 + i] = p[i] - air[i] * 0.09;
      }
    });
    l.geometry.attributes.position.needsUpdate = true;
  });
  return (
    <lineSegments ref={lines} frustumCulled={false} visible={false}>
      <bufferGeometry><bufferAttribute attach="attributes-position" args={[points, 3]} /></bufferGeometry>
      <lineBasicMaterial color="#9fd8ff" transparent opacity={0.7} depthWrite={false} />
    </lineSegments>
  );
}

function Room() {
  const [rx, ry, rz] = ROOM;
  return (
    <group>
      {/* walls as faint outlines */}
      <mesh position={[0, ry, rz / 2]} rotation={[Math.PI / 2, 0, 0]}>
        <planeGeometry args={[rx * 2, rz]} />
        <meshStandardMaterial color="#20252e" transparent opacity={0.55} />
      </mesh>
      <mesh position={[-rx, 0, rz / 2]} rotation={[Math.PI / 2, Math.PI / 2, 0]}>
        <planeGeometry args={[ry * 2, rz]} />
        <meshStandardMaterial color="#1c2129" transparent opacity={0.55} />
      </mesh>
      <mesh position={[rx, 0, rz / 2]} rotation={[Math.PI / 2, -Math.PI / 2, 0]}>
        <planeGeometry args={[ry * 2, rz]} />
        <meshStandardMaterial color="#1c2129" transparent opacity={0.55} />
      </mesh>
      {/* landing pad */}
      <mesh position={[0, 0, 0.001]}>
        <ringGeometry args={[0.16, 0.2, 48]} />
        <meshBasicMaterial color="#4fc3f7" />
      </mesh>
      {/* practice hoops */}
      {HOOPS.map(({ at: [x, y, z], turn }, i) => (
        <group key={i} position={[x, y, z]} rotation={[0, 0, turn]}>
          <mesh rotation={[Math.PI / 2, 0, 0]}>
            <torusGeometry args={[HOOP.radius, HOOP.tube, 12, 48]} />
            <meshStandardMaterial color="#ff8a65" emissive="#ff5722" emissiveIntensity={0.3} />
          </mesh>
          <mesh position={[0, 0, -(z + HOOP.radius) / 2]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[HOOP.post, HOOP.post, z - HOOP.radius, 8]} />
            <meshStandardMaterial color="#5f6368" />
          </mesh>
        </group>
      ))}
    </group>
  );
}

export default function Scene({ engine, table, view, explode, onReady }: { engine: Engine; table: PlacementTable | null; view: View; explode: number; onReady: () => void }) {
  return (
    <Canvas shadows camera={{ fov: 50, near: 0.01, far: 100, position: [0, 1.45, 1.9] }} dpr={[1, 2]}>
      <color attach="background" args={["#11141a"]} />
      <hemisphereLight args={["#cfd8ff", "#202020", 0.9]} />
      <directionalLight position={[3, 6, 2]} intensity={1.6} castShadow />
      <Grid args={[8, 8]} cellSize={0.25} sectionSize={1} cellColor="#2a3140" sectionColor="#3d4759" fadeDistance={14} infiniteGrid={false} />
      <group rotation={[-Math.PI / 2, 0, 0]}>
        <Room />
        <Boxes engine={engine} />
        {view !== "inspect" && <WindStreaks engine={engine} />}
        <Suspense fallback={null}>{table && <Drone engine={engine} table={table} explode={explode} view={view} onReady={onReady} />}</Suspense>
      </group>
      <ContactShadows position={[0, 0.001, 0]} opacity={0.5} scale={10} blur={2.5} far={3} />
      {view === "inspect" && <OrbitControls target={[0, 0.5, 0]} makeDefault minDistance={0.15} maxDistance={2} />}
    </Canvas>
  );
}
