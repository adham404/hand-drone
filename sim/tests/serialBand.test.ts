import { test } from "node:test";
import assert from "node:assert/strict";
import { RAW_LEN, RawParser, crc16, encodeRaw } from "../lib/input/serialBand.ts";

test("CRC-16/CCITT-FALSE check value", () => {
  assert.equal(crc16(new TextEncoder().encode("123456789")), 0x29b1);
});

test("RAW packets parse through noise, split chunks and a corrupted packet", () => {
  const a = encodeRaw({ seq: 1, q: [1, 0, 0, 0], h: 0.25, button: true, battMv: 3900 });
  const b = encodeRaw({ seq: 2, q: [0, 1, 0, 0], h: -0.1, button: false, battMv: 3890 });
  const bad = encodeRaw({ seq: 3, q: [1, 0, 0, 0], h: 0, button: false, battMv: 1 });
  bad[10] ^= 0xff;
  const stream = new Uint8Array([7, 7, 0x48, ...a, ...bad, ...b]);
  const p = new RawParser();
  const got = [...p.push(stream.slice(0, 20)), ...p.push(stream.slice(20))];
  assert.equal(RAW_LEN, a.length);
  assert.deepEqual(got.map((s) => s.seq), [1, 2]);
  assert.equal(got[0].button, true);
  assert.ok(Math.abs(got[1].h + 0.1) < 1e-6);
  assert.equal(p.bad, 1);
});
