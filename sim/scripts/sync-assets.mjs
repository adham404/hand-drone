// Copies what the simulator loads into public/ before `next dev` and `next build`:
//   public/models/   every GLB the CAD and the PCB exports made, and the assemblies' placement tables, so the
//                    simulator draws exactly the parts SolidCraft and KiCad built (hardware/cad/export/,
//                    hardware/pcb/*/export/)
//   public/mediapipe/  MediaPipe's WebAssembly files, served from the site itself
import { cpSync, existsSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from "node:fs";
import { createHash } from "node:crypto";
import path from "node:path";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const sim = path.resolve(here, "..");
const hw = path.resolve(sim, "..", "hardware");
const out = path.join(sim, "public", "models");
mkdirSync(out, { recursive: true });

const manifest = {};
const copy = (src, name) => {
  cpSync(src, path.join(out, name));
  manifest[name] = createHash("sha256").update(readFileSync(src)).digest("hex").slice(0, 16);
};
const cad = path.join(hw, "cad", "export");
for (const f of readdirSync(cad)) if (f.endsWith(".glb")) copy(path.join(cad, f), f);
for (const b of readdirSync(path.join(hw, "pcb"))) {
  const g = path.join(hw, "pcb", b, "export", `${b}.glb`);
  if (existsSync(g)) copy(g, `${b}.glb`);
}
for (const f of readdirSync(cad)) {
  if (!f.endsWith("-placements.json")) continue;
  const t = JSON.parse(readFileSync(path.join(cad, f), "utf8"));
  for (const p of t.parts) p.glb = path.basename(p.glb); // all models sit flat in public/models
  writeFileSync(path.join(out, f), JSON.stringify(t, null, 1));
}
writeFileSync(path.join(out, "manifest.json"), JSON.stringify(manifest, null, 1));

const wasm = path.join(sim, "node_modules", "@mediapipe", "tasks-vision", "wasm");
mkdirSync(path.join(sim, "public", "mediapipe", "wasm"), { recursive: true });
for (const f of ["vision_wasm_internal.js", "vision_wasm_internal.wasm"]) // the hand landmarker's runtime only
  cpSync(path.join(wasm, f), path.join(sim, "public", "mediapipe", "wasm", f));
console.log(`sync-assets: ${Object.keys(manifest).length} models, placements, MediaPipe wasm -> public/`);
