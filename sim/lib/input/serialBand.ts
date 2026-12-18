// The real band over USB (Web Serial): RAW packets of spec/protocol.md section 3, 100 Hz.
//   header: magic u16 0x4448 ("HD"), version u8 = 1, type u8 = 3, seq u16
//   q f32 x4 (w, x, y, z), h f32, button u8, band_batt_mv u16, crc u16 (CRC-16/CCITT-FALSE over the rest)
// All little-endian, 31 bytes.

import type { Quat } from "../control/mapping.ts";

export const RAW_LEN = 31;
export const MAGIC = 0x4448;

export interface RawSample { seq: number; q: Quat; h: number; button: boolean; battMv: number }

export function crc16(bytes: Uint8Array, start = 0, end = bytes.length): number {
  let crc = 0xffff;
  for (let i = start; i < end; i++) {
    crc ^= bytes[i] << 8;
    for (let b = 0; b < 8; b++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xffff : (crc << 1) & 0xffff;
  }
  return crc;
}

/** Build a RAW packet (the band firmware does the same; used by the tests). */
export function encodeRaw(s: RawSample): Uint8Array {
  const b = new Uint8Array(RAW_LEN);
  const v = new DataView(b.buffer);
  v.setUint16(0, MAGIC, true);
  v.setUint8(2, 1);
  v.setUint8(3, 3);
  v.setUint16(4, s.seq & 0xffff, true);
  s.q.forEach((x, i) => v.setFloat32(6 + 4 * i, x, true));
  v.setFloat32(22, s.h, true);
  v.setUint8(26, s.button ? 1 : 0);
  v.setUint16(27, s.battMv, true);
  v.setUint16(29, crc16(b, 0, 29), true);
  return b;
}

/** Streams bytes in, yields every valid RAW packet; resynchronises on the magic after noise or a bad CRC. */
export class RawParser {
  private buf = new Uint8Array(0);
  bad = 0;

  push(chunk: Uint8Array): RawSample[] {
    const merged = new Uint8Array(this.buf.length + chunk.length);
    merged.set(this.buf);
    merged.set(chunk, this.buf.length);
    const out: RawSample[] = [];
    let i = 0;
    while (merged.length - i >= RAW_LEN) {
      if (merged[i] !== (MAGIC & 0xff) || merged[i + 1] !== MAGIC >> 8 || merged[i + 2] !== 1 || merged[i + 3] !== 3) {
        i++;
        continue;
      }
      const v = new DataView(merged.buffer, merged.byteOffset + i, RAW_LEN);
      if (v.getUint16(29, true) !== crc16(merged, i, i + 29)) {
        this.bad++;
        i++;
        continue;
      }
      out.push({
        seq: v.getUint16(4, true),
        q: [v.getFloat32(6, true), v.getFloat32(10, true), v.getFloat32(14, true), v.getFloat32(18, true)],
        h: v.getFloat32(22, true),
        button: v.getUint8(26) !== 0,
        battMv: v.getUint16(27, true),
      });
      i += RAW_LEN;
    }
    this.buf = merged.slice(i);
    return out;
  }
}

// Minimal Web Serial types (not in TypeScript's DOM library yet).
interface SerialPortLike {
  open(o: { baudRate: number }): Promise<void>;
  readable: ReadableStream<Uint8Array> | null;
  close(): Promise<void>;
}

/** Ask for the band's USB port and read RAW samples until stop() or unplug. */
export async function connectBand(onSample: (s: RawSample) => void): Promise<{ stop: () => Promise<void> }> {
  const serial = (navigator as unknown as { serial?: { requestPort(): Promise<SerialPortLike> } }).serial;
  if (!serial) throw new Error("This browser has no Web Serial (use Chrome or Edge on a computer).");
  const port = await serial.requestPort();
  await port.open({ baudRate: 921600 });
  const reader = port.readable!.getReader();
  const parser = new RawParser();
  let running = true;
  (async () => {
    try {
      while (running) {
        const { value, done } = await reader.read();
        if (done) break;
        if (value) for (const s of parser.push(value)) onSample(s);
      }
    } catch {
      /* unplugged */
    }
  })();
  return {
    stop: async () => {
      running = false;
      await reader.cancel().catch(() => {});
      reader.releaseLock();
      await port.close().catch(() => {});
    },
  };
}
