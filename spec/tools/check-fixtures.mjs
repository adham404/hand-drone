// Replays spec/fixtures/control-mapping.json through an implementation and compares outputs.
// Default: the reference implementation. Ports provide the same `step`/`initialState` API:
//   node spec/tools/check-fixtures.mjs path/to/port.mjs
import { readFileSync } from 'node:fs';
import { pathToFileURL, fileURLToPath } from 'node:url';
import path from 'node:path';

const target = process.argv[2]
  ? pathToFileURL(path.resolve(process.argv[2])).href
  : new URL('../reference/control_mapping.mjs', import.meta.url).href;
const impl = await import(target);
const fx = JSON.parse(readFileSync(fileURLToPath(new URL('../fixtures/control-mapping.json', import.meta.url)), 'utf8'));

let failures = 0;
for (const sc of fx.scenarios) {
  let state = impl.initialState();
  for (const [i, { input, output }] of sc.ticks.entries()) {
    const r = impl.step(state, input, fx.params);
    state = r.state;
    const o = r.output;
    const bad = [];
    for (const k of ['roll', 'pitch', 'yaw', 'climb', 'targetAlt'])
      if (Math.abs(o[k] - output[k]) > fx.tolerance) bad.push(`${k} ${o[k]} != ${output[k]}`);
    if (o.mode !== output.mode) bad.push(`mode ${o.mode} != ${output.mode}`);
    if (o.events.join() !== output.events.join()) bad.push(`events [${o.events}] != [${output.events}]`);
    if (bad.length) { console.log(`FAIL ${sc.name} tick ${i}: ${bad.join('; ')}`); failures++; break; }
  }
  if (!failures) console.log(`ok   ${sc.name}`);
}
console.log(failures ? `${failures} scenario(s) failed` : `all ${fx.scenarios.length} scenarios pass`);
process.exit(failures ? 1 : 0);
