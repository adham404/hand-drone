// The drone's mass, centre of mass and inertia, from the CAD: every part's own mesh (hardware/cad/export/*.glb) at its
// place in the assembly, scaled to its mass in spec/budgets.md. Writes lib/sim/drone-body.json for the physics.
//   node scripts/mass-properties.mjs          (run it again after changing the CAD or the budget)
import { readFileSync, writeFileSync, existsSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url)), hw = path.resolve(here, "../../hardware");
const table = JSON.parse(readFileSync(path.join(hw, "cad/export/drone-assembly-placements.json"), "utf8"));

// kg each, spec/budgets.md. Spacers are in the wiring and hardware allowance, spread over the stack below.
const MASS = {
  frame: 0.0424, canopy: 0.0039, "foot-tpu": 0.0003, "fc-micoair743v2": 0.010, "motor-f1404": 0.00934,
  "prop-76-5-ccw": 0.00225, "prop-76-5-cw": 0.00225, "flow-mtf-01": 0.0045, link: 0.003, "battery-4s-650": 0.074,
};
const WIRING = { kg: 0.012, size: [0.040, 0.034, 0.020], at: [0, 0, 0.014] }; // wires, XT30 lead, screws, strap

/** Triangles of a GLB, in the CAD's z-up frame, metres. */
function triangles(file) {
  const b = readFileSync(file), n = b.readUInt32LE(12), g = JSON.parse(b.subarray(20, 20 + n)), bin = b.subarray(28 + n);
  const get = (i) => {
    const a = g.accessors[i], v = g.bufferViews[a.bufferView], comps = { SCALAR: 1, VEC3: 3 }[a.type];
    const size = { 5121: 1, 5123: 2, 5125: 4, 5126: 4 }[a.componentType], stride = v.byteStride ?? size * comps;
    const o = (v.byteOffset ?? 0) + (a.byteOffset ?? 0), read = { 5121: "readUInt8", 5123: "readUInt16LE", 5125: "readUInt32LE", 5126: "readFloatLE" }[a.componentType];
    return Array.from({ length: a.count }, (_, k) => Array.from({ length: comps }, (_, c) => bin[read](o + k * stride + c * size)));
  };
  const out = [];
  const mul = (a, c) => Array.from({ length: 16 }, (_, i) => [0, 1, 2, 3].reduce((s, k) => s + a[k * 4 + (i % 4)] * c[Math.floor(i / 4) * 4 + k], 0));
  const local = (nd) => {
    if (nd.matrix) return nd.matrix;
    const [x, y, z, w] = nd.rotation ?? [0, 0, 0, 1], [sx, sy, sz] = nd.scale ?? [1, 1, 1], t = nd.translation ?? [0, 0, 0];
    return [(1 - 2 * (y * y + z * z)) * sx, 2 * (x * y + z * w) * sx, 2 * (x * z - y * w) * sx, 0,
      2 * (x * y - z * w) * sy, (1 - 2 * (x * x + z * z)) * sy, 2 * (y * z + x * w) * sy, 0,
      2 * (x * z + y * w) * sz, 2 * (y * z - x * w) * sz, (1 - 2 * (x * x + y * y)) * sz, 0, ...t, 1];
  };
  const walk = (i, m) => {
    const nd = g.nodes[i], w = mul(m, local(nd));
    for (const pr of nd.mesh === undefined ? [] : g.meshes[nd.mesh].primitives) {
      const pos = get(pr.attributes.POSITION).map(([x, y, z]) => {
        const q = [0, 1, 2].map((r) => w[r] * x + w[4 + r] * y + w[8 + r] * z + w[12 + r]);
        return [q[0], -q[2], q[1]]; // glTF's y-up back to z-up
      });
      const idx = pr.indices === undefined ? pos.map((_, k) => k) : get(pr.indices).map((v) => v[0]);
      for (let k = 0; k < idx.length; k += 3) out.push([pos[idx[k]], pos[idx[k + 1]], pos[idx[k + 2]]]);
    }
    for (const c of nd.children ?? []) walk(c, w);
  };
  for (const r of g.scenes[g.scene ?? 0].nodes) walk(r, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
  return out;
}

const boxMoments = (kg, s, at) => ({ kg, com: at, second: [0, 1, 2].map((i) => [0, 1, 2].map((j) => kg * at[i] * at[j] + (i === j ? (kg * s[i] ** 2) / 12 : 0))) });

/** Mass, centre and second moments (integral of x_i x_j dm) of a solid of the given mass. */
function solid(tris, kg) {
  let vol = 0;
  const c = [0, 0, 0], S = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const [a, b, d] of tris) {
    const v = (a[0] * (b[1] * d[2] - b[2] * d[1]) - a[1] * (b[0] * d[2] - b[2] * d[0]) + a[2] * (b[0] * d[1] - b[1] * d[0])) / 6;
    vol += v;
    for (let i = 0; i < 3; i++) {
      c[i] += (v * (a[i] + b[i] + d[i])) / 4;
      for (let j = 0; j < 3; j++) {
        const sum = (a[i] + b[i] + d[i]) * (a[j] + b[j] + d[j]);
        S[i][j] += (v * (sum + a[i] * a[j] + b[i] * b[j] + d[i] * d[j])) / 20;
      }
    }
  }
  return { vol, kg, com: c.map((v) => v / vol), second: S.map((r) => r.map((v) => (v * kg) / vol)) };
}

const cache = {}, parts = [boxMoments(WIRING.kg, WIRING.size, WIRING.at)];
let rotorSpin = 0;
for (const p of table.parts) {
  const kg = MASS[p.part];
  if (kg === undefined) { if (!p.part.startsWith("spacer")) throw new Error(`no mass for ${p.part}`); continue; }
  const at = p.at.map((v) => v / 1000);
  let m = cache[p.part];
  if (!m) {
    const file = [path.join(hw, "cad/export", `${p.part}.glb`), path.join(hw, "pcb", p.part, "export", `${p.part}.glb`)].find(existsSync);
    const tris = triangles(file), flat = tris.flat();
    const lo = [0, 1, 2].map((i) => flat.reduce((s, v) => Math.min(s, v[i]), Infinity)), hi = [0, 1, 2].map((i) => flat.reduce((s, v) => Math.max(s, v[i]), -Infinity));
    // the circuit boards' exports are open shells of many components: a box of the same size is closer
    m = p.part === "link" ? boxMoments(kg, hi.map((v, i) => v - lo[i]), hi.map((v, i) => (v + lo[i]) / 2)) : solid(tris, kg);
    m.size = hi.map((v, i) => v - lo[i]);
    cache[p.part] = m;
    console.log(p.part.padEnd(18), `${(kg * 1000).toFixed(2)} g`, "size mm", m.size.map((v) => (v * 1000).toFixed(1)).join(" x "), "centre mm", m.com.map((v) => (v * 1000).toFixed(1)).join(" "), m.vol ? `${((kg * 1e-3) / (m.vol)).toFixed(2)} g/cm3 mean` : "box");
  }
  if (p.spin) rotorSpin = m.second[0][0] + m.second[1][1];
  const turn = ((p.rz ?? 0) * Math.PI) / 180, R = [[Math.cos(turn), -Math.sin(turn), 0], [Math.sin(turn), Math.cos(turn), 0], [0, 0, 1]];
  const rc = R.map((r) => r.reduce((s, v, k) => s + v * m.com[k], 0));
  const rs = R.map((ri) => R.map((rj) => ri.reduce((s, a, k) => s + rj.reduce((q, b, l) => q + a * b * m.second[k][l], 0), 0)));
  parts.push({ kg, com: rc.map((v, i) => v + at[i]), second: rs.map((r, i) => r.map((v, j) => v + kg * (rc[i] * at[j] + at[i] * rc[j] + at[i] * at[j]))) });
}
const kg = parts.reduce((s, p) => s + p.kg, 0);
const com = [0, 1, 2].map((i) => parts.reduce((s, p) => s + p.kg * p.com[i], 0) / kg);
const S = [0, 1, 2].map((i) => [0, 1, 2].map((j) => parts.reduce((s, p) => s + p.second[i][j], 0) - kg * com[i] * com[j]));
const tr = S[0][0] + S[1][1] + S[2][2];
const I = S.map((r, i) => r.map((v, j) => (i === j ? tr - v : -v)));
const off = Math.max(Math.abs(I[0][1]), Math.abs(I[0][2]), Math.abs(I[1][2]));
if (off > 0.02 * I[0][0]) throw new Error("the axes are not principal: the physics assumes they are");
const bell = 0.5 * MASS["motor-f1404"] * 0.0082 ** 2; // about half the motor turns with the prop, near the bell's wall
const r = (v, n = 4) => +v.toPrecision(n);
const out = {
  source: "sim/scripts/mass-properties.mjs from hardware/cad/export and spec/budgets.md", units: "kg, m, kg m2; x right, y forward, z up, origin at the frame's underside",
  mass: r(kg), com: com.map((v) => +v.toFixed(5)), inertia: [r(I[0][0]), r(I[1][1]), r(I[2][2])], rotorInertia: r(rotorSpin + bell, 3),
  rotors: table.parts.filter((p) => p.spin).map((p) => ({ at: p.at.map((v) => +(v / 1000).toFixed(5)), spin: p.spin === "CCW" ? 1 : -1 })),
  frame: cache.frame.size.map((v) => r(v)), battery: cache["battery-4s-650"].size.map((v) => r(v)), batteryAt: table.parts.find((p) => p.id === "battery").at.map((v) => v / 1000),
  feet: table.parts.filter((p) => p.part === "foot-tpu").map((p) => p.at.map((v) => v / 1000)), foot: cache["foot-tpu"].size.map((v) => r(v)),
};
writeFileSync(path.resolve(here, "../lib/sim/drone-body.json"), JSON.stringify(out, null, 2) + "\n");
console.log("off-axis inertia", off, "\n", JSON.stringify(out, null, 1));
