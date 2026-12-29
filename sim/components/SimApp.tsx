"use client";

import { useProgress } from "@react-three/drei";
import dynamic from "next/dynamic";
import { Component, useCallback, useEffect, useRef, useState, type ReactNode } from "react";
import { Engine, type Source } from "@/lib/engine";
import type { MappingEvent } from "@/lib/control/mapping";
import { startCamera, type CameraHandle } from "@/lib/input/camera";
import { connectBand } from "@/lib/input/serialBand";
import { HandRecorder, RECORD_SECONDS } from "@/lib/input/recorder";
import { loadTable, type PlacementTable } from "./CadAssembly";
import type { View } from "./Scene";

const Scene = dynamic(() => import("./Scene"), { ssr: false });
const BandView = dynamic(() => import("./BandView"), { ssr: false });

// The band's haptic patterns (spec/control-mapping.md rule 7), played as beeps and, on phones, vibration.
const CUES: Record<MappingEvent, number[]> = {
  engage: [60], pause: [60, 80, 60], takeoff: [300], land: [300], disarm: [300, 120, 300, 120, 300],
  setup: [60, 80, 60], setupReady: [60], setupDone: [300], setupFail: [60, 120, 60, 120, 60],
};

const FORWARD_KEY = "hand-drone-band-forward";

function cue(ctx: AudioContext | null, e: MappingEvent) {
  const pattern = CUES[e];
  if (typeof navigator !== "undefined" && "vibrate" in navigator) navigator.vibrate(pattern);
  if (!ctx) return;
  let t = ctx.currentTime;
  pattern.forEach((ms, i) => {
    if (i % 2 === 0) {
      const o = ctx.createOscillator(), g = ctx.createGain();
      o.frequency.value = e === "disarm" ? 220 : 520;
      g.gain.setValueAtTime(0.08, t);
      g.gain.exponentialRampToValueAtTime(0.0001, t + ms / 1000);
      o.connect(g).connect(ctx.destination);
      o.start(t);
      o.stop(t + ms / 1000);
    }
    t += ms / 1000;
  });
}

interface Snap {
  mode: string; alt: number; target: number; speed: number; volts: number; armed: boolean; crashed: boolean; amps: number; lean: number; air: number;
  roll: number; pitch: number; yaw: number; climb: number; present: boolean; leaving: string | null; setup: "rest" | "tilt" | null; log: { t: number; text: string }[];
}

const LEAVING: Record<string, string> = {
  bottom: "Raise your hand: it is leaving the camera picture", top: "Lower your hand a little: the camera cannot read its tilt at lens height",
  side: "Move your hand to the middle: tilt is read best there",
};

const SETUP = {
  rest: "Setting forward: hold your hand the way you will fly, palm down, and keep still",
  tilt: "Now tilt your hand straight ahead and hold it there",
};

const HINT: Record<string, Record<Source, string>> = {
  LANDED: {
    keyboard: "Hold Space for 1 s to take off (Space is the band's button)",
    camera: "Hold Space or the button below for 1 s to take off",
    band: "Hold the band's button for 1 s to take off, or double-press it to set which way is forward",
  },
  PAUSED: {
    keyboard: "Hovering. Press P to turn your palm down and take control",
    camera: "Hovering. Show the back of your hand, palm down, and hold still",
    band: "Hovering. Turn your palm down and hold still to take control",
  },
  ENGAGED: {
    keyboard: "W/S tilt forward/back · A/D tilt sideways · Q/E twist · R/F raise/lower · P palm up to stop",
    camera: "Tilt to fly · twist to turn · raise or lower to climb · turn your palm up to stop",
    band: "Tilt to fly · twist to turn · raise or lower to climb · turn your palm up to stop",
  },
  LANDING: { keyboard: "Landing…", camera: "Landing…", band: "Landing…" },
};

/** A model that fails to load throws inside its canvas: keep that from taking the whole page down. */
class Contain extends Component<{ onError?: () => void; children: ReactNode }, { broken: boolean }> {
  state = { broken: false };
  static getDerivedStateFromError() { return { broken: true }; }
  componentDidCatch() { this.props.onError?.(); }
  render() { return this.state.broken ? null : this.props.children; }
}

/** Shown until the drone's models are in: the simulator cannot fly before that. */
function Loading({ failed: broken }: { failed: boolean }) {
  const { loaded, total } = useProgress();
  return (
    <div className="loading" role="status">
      <b>{broken ? "Could not load the drone" : "Loading the drone…"}</b>
      {broken
        ? <span>Check your connection and reload the page.</span>
        : <><progress max={total || 1} value={total ? loaded : undefined} />
            <span>{total ? `${loaded} of ${total} files` : "Starting"}</span></>}
    </div>
  );
}

export default function SimApp() {
  const engine = useRef<Engine | null>(null);
  if (!engine.current) engine.current = new Engine();
  const e = engine.current;
  const [drone, setDrone] = useState<PlacementTable | null>(null);
  const [band, setBand] = useState<PlacementTable | null>(null);
  const [snap, setSnap] = useState<Snap | null>(null);
  const [source, setSource] = useState<Source>("keyboard");
  const [view, setView] = useState<View>("pilot");
  const [explode, setExplode] = useState(0);
  const [status, setStatus] = useState("");
  const [modelsIn, setModelsIn] = useState(false);
  const [physicsIn, setPhysicsIn] = useState(false);
  const ready = modelsIn && physicsIn;
  const [failed, setFailed] = useState(false);
  const onReady = useCallback(() => setModelsIn(true), []);
  const onFail = useCallback(() => { setFailed(true); setModelsIn(false); }, []);
  const [showHelp, setShowHelp] = useState(false);
  const [showSettings, setShowSettings] = useState(false);
  const [, force] = useState(0);
  const cam = useRef<CameraHandle | null>(null);
  const serial = useRef<{ stop: () => Promise<void> } | null>(null);
  const overlay = useRef<HTMLCanvasElement>(null);
  const recorder = useRef<HandRecorder | null>(null);
  const [recording, setRecording] = useState(false);
  const audio = useRef<AudioContext | null>(null);

  useEffect(() => {
    e.load().then(() => setPhysicsIn(true)).catch(() => setFailed(true));
    loadTable("drone-assembly").then(setDrone).catch(() => setFailed(true));
    loadTable("band-assembly").then(setBand).catch(() => {});
    try { e.bandForward = Number(localStorage.getItem(FORWARD_KEY)) || 0; } catch { /* storage blocked: set up again */ }
    e.onEvent = (ev) => {
      cue(audio.current, ev);
      if (ev === "setupDone") try { localStorage.setItem(FORWARD_KEY, String(e.map.forward)); } catch { /* as above */ }
    };
    const id = setInterval(() => {
      const d = e.drone, o = e.out;
      setSnap({
        mode: o.mode, alt: Math.max(0, d.pos[2]), target: o.targetAlt, speed: Math.hypot(d.vel[0], d.vel[1]), volts: d.volts,
        armed: d.armed, crashed: d.crashed, amps: d.amps, lean: (Math.acos(Math.min(1, Math.max(-1, 1 - 2 * (d.q[1] ** 2 + d.q[2] ** 2)))) * 180) / Math.PI, air: Math.hypot(d.air[0], d.air[1]), roll: o.roll, pitch: o.pitch, yaw: o.yaw, climb: o.climb, present: e.input().present, leaving: e.imu.leaving, setup: e.map.setup,
        log: e.log.map((l) => ({ t: l.t, text: l.text })),
      });
    }, 100);
    return () => clearInterval(id);
  }, [e]);

  // the instructions open by themselves only where they do not cover the simulator (same width as globals.css)
  useEffect(() => setShowHelp(window.innerWidth > 1000), []);

  // keyboard: the virtual hand, and Space as the band's button
  useEffect(() => {
    const down = (ev: KeyboardEvent) => {
      if ((ev.target as HTMLElement)?.tagName === "INPUT") return;
      if (!audio.current) audio.current = new AudioContext();
      if (ev.code === "Space") { e.button = true; ev.preventDefault(); return; }
      if (ev.code === "KeyP" && !ev.repeat) { e.kb.palmUp = !e.kb.palmUp; return; }
      e.kb.keys.add(ev.code);
    };
    const up = (ev: KeyboardEvent) => {
      if (ev.code === "Space") { e.button = false; return; }
      e.kb.keys.delete(ev.code);
    };
    window.addEventListener("keydown", down);
    window.addEventListener("keyup", up);
    return () => { window.removeEventListener("keydown", down); window.removeEventListener("keyup", up); };
  }, [e]);

  const choose = useCallback(async (s: Source) => {
    if (!audio.current) audio.current = new AudioContext();
    cam.current?.stop();
    cam.current = null;
    recorder.current = null;
    setRecording(false);
    await serial.current?.stop();
    serial.current = null;
    e.source = s;
    setSource(s);
    setStatus("");
    if (s === "camera") {
      setStatus("Loading the hand model…");
      try {
        cam.current = await startCamera((time, f) => {
          if (f) e.imu.update(e.t, f, e.out.mode === "ENGAGED");
          const rec = recorder.current;
          if (rec?.add(time, f, e)) {
            recorder.current = null;
            setRecording(false);
            const url = URL.createObjectURL(new Blob([rec.json(e)], { type: "application/json" }));
            Object.assign(document.createElement("a"), { href: url, download: "hand-recording.json" }).click();
            setTimeout(() => URL.revokeObjectURL(url), 1000);
          }
        }, overlay.current);
        setStatus("");
      } catch (err) {
        setStatus(`Camera unavailable: ${(err as Error).message}`);
        e.source = "keyboard";
        setSource("keyboard");
      }
    }
    if (s === "band") {
      try {
        serial.current = await connectBand((smp) => e.bandSample(smp));
      } catch (err) {
        setStatus(`Band not connected: ${(err as Error).message}`);
        e.source = "keyboard";
        setSource("keyboard");
      }
    }
  }, [e]);

  const hold = (on: boolean) => { e.button = on; if (!audio.current) audio.current = new AudioContext(); };
  const mode = snap?.mode ?? "LANDED";
  const bar = (v: number) => ({ left: `${50 + Math.min(0, v) * 50}%`, width: `${Math.abs(v) * 50}%` });

  return (
    <main className="sim">
      <div className="scene"><Contain onError={onFail}><Scene engine={e} table={drone} view={view} explode={explode} onReady={onReady} /></Contain></div>
      {!ready && <Loading failed={failed} />}

      <section className="panel hud">
        <h1>Hand-Drone <span>simulator</span></h1>
        <div className="seg">
          {(["keyboard", "camera", "band"] as Source[]).map((s) => (
            <button key={s} className={source === s ? "on" : ""} onClick={() => choose(s)}>
              {s === "keyboard" ? "Keyboard" : s === "camera" ? "Camera" : "Band (USB)"}
            </button>
          ))}
        </div>
        {status && <p className="status">{status}</p>}
        <div className={`mode m-${mode}`}>{mode}</div>
        <p className="hint">{failed ? "The drone did not load, so it cannot fly" : !ready ? "Take-off unlocks when the drone has loaded" : snap?.crashed ? "The drone has tipped over. Press Reset to put it back on its pad" : source === "camera" && mode !== "LANDED" && !snap?.present ? "No hand in view: hovering" : source === "camera" && snap?.present && snap.leaving ? LEAVING[snap.leaving] : snap?.setup ? SETUP[snap.setup] : HINT[mode][source]}</p>
        <dl>
          <dt>Altitude</dt><dd>{snap ? `${snap.alt.toFixed(2)} m` : "–"}<small> → {snap?.target.toFixed(2) ?? "–"}</small></dd>
          <dt>Speed</dt><dd>{snap ? `${snap.speed.toFixed(2)} m/s` : "–"}</dd>
          <dt>Battery</dt><dd>{snap ? `${snap.volts.toFixed(2)} V` : "–"}</dd>
          <dt className="wide">Current</dt><dd className="wide">{snap ? `${snap.amps.toFixed(1)} A` : "–"}</dd>
          <dt className="wide">Lean</dt><dd className="wide">{snap ? `${snap.lean.toFixed(0)}°` : "–"}</dd>
          <dt className="wide">Wind at the drone</dt><dd className="wide">{snap ? `${snap.air.toFixed(1)} m/s` : "–"}</dd>
        </dl>
        {(["pitch", "roll", "yaw", "climb"] as const).map((k) => (
          <div key={k} className="axis">
            <span>{k}</span>
            <div className="bar"><i style={bar(snap?.[k] ?? 0)} /></div>
            <code>{(snap?.[k] ?? 0).toFixed(2)}</code>
          </div>
        ))}
        <ul className="log">{snap?.log.map((l, i) => <li key={i}>{l.text}</li>)}</ul>
      </section>

      <nav className="panel tools">
        <div className="seg">
          {(["pilot", "chase", "inspect"] as View[]).map((v) => (
            <button key={v} className={view === v ? "on" : ""} onClick={() => setView(v)}>
              {v === "pilot" ? "Your view" : v === "chase" ? "Chase" : "Inspect CAD"}
            </button>
          ))}
        </div>
        {view === "inspect" && (
          <label className="row">Explode <input type="range" min={0} max={3} step={0.05} value={explode} onChange={(ev) => setExplode(+ev.target.value)} /></label>
        )}
        <div className="row">
          <button onClick={() => { e.reset(); force((x) => x + 1); }}>Reset</button>
          <button onClick={() => setShowSettings((x) => !x)}>Settings</button>
          <button onClick={() => setShowHelp((x) => !x)}>How to fly</button>
        </div>
        <WindControls engine={e} onChange={() => force((x) => x + 1)} />
        {showSettings && <Settings engine={e} onChange={() => force((x) => x + 1)} />}
      </nav>

      <aside className="panel inputs">
        {/* always the same canvas: the camera starts drawing on it before React shows it */}
        <div className="cambox" hidden={source !== "camera"}>
          <canvas ref={overlay} width={320} height={240} className="cam" />
          <span>{snap?.present ? `${e.imu.hand.toLowerCase()} hand` : "no hand"}</span>
          <button disabled={recording || !!status} title="Saves hand points, not video, to a file on this computer"
            onClick={() => { recorder.current = new HandRecorder(); setRecording(true); }}>
            {recording ? "Recording…" : `Record ${RECORD_SECONDS} s`}
          </button>
        </div>
        <div className="band">{/* the band loads after the drone, so take-off unlocks sooner */}<Contain><BandView engine={e} table={ready ? band : null} /></Contain><span>your band</span></div>
        {source !== "band" && (
          <button className="bandbtn" disabled={!ready} onPointerDown={() => hold(true)} onPointerUp={() => hold(false)} onPointerLeave={() => hold(false)}>
            Band button <small>(or Space)</small>
          </button>
        )}
      </aside>

      {showHelp && (
        <section className="panel help">
          <button className="close" onClick={() => setShowHelp(false)}>×</button>
          <h2>Your hand is the drone</h2>
          <ol>
            <li><b>Take off:</b> hold the band&apos;s button (Space) for 1 second.</li>
            <li><b>Take control:</b> hold your hand flat, palm down. After a moment the drone follows it.</li>
            <li><b>Fly:</b> tilt your hand forward, back or sideways. Twist it to turn. Raise or lower it to climb.</li>
            <li><b>Stop:</b> turn your palm up. The drone hovers where it is; turn your palm down again to carry on from wherever your arm is.</li>
            <li><b>Land:</b> hold the button for 1 second. <b>Emergency stop:</b> press it twice quickly.</li>
          </ol>
          <p>For the camera, hold your hand in the lower middle of the picture, fingers toward the screen. The drone is drawn from the files the hardware is made from; <b>Inspect CAD</b> takes it apart.</p>
          <p>It flies by simulated physics, with the real design&apos;s size and weight. In <b>Wind</b> it leans to hold its place; too much blows it away. If it tips over, press <b>Reset</b>.</p>
        </section>
      )}
    </main>
  );
}

const TOWARD = ["away ↑", "away right ↗", "right →", "nearer right ↘", "nearer ↓", "nearer left ↙", "left ←", "away left ↖"];

function WindControls({ engine, onChange }: { engine: Engine; onChange: () => void }) {
  const w = engine.flight.wind;
  const set = (change: Partial<typeof w>) => { Object.assign(w, change); onChange(); };
  return (
    <div className="wind">
      <label className="row">Wind
        <input type="range" min={0} max={12} step={0.5} value={w.speed} onChange={(ev) => set({ speed: +ev.target.value })} />
        <code>{w.speed} m/s</code>
      </label>
      {w.speed > 0 && <>
        <label className="row">Blows
          <select value={w.toward} onChange={(ev) => set({ toward: +ev.target.value })}>
            {TOWARD.map((t, i) => <option key={t} value={i * 45}>{t}</option>)}
          </select>
        </label>
        <label className="row">Gusts
          <input type="range" min={0} max={0.6} step={0.05} value={w.gust} onChange={(ev) => set({ gust: +ev.target.value })} />
          <code>{Math.round(w.gust * 100)} %</code>
        </label>
      </>}
    </div>
  );
}

function Settings({ engine, onChange }: { engine: Engine; onChange: () => void }) {
  const p = engine.params, f = engine.flight, o = engine.imu.opts;
  const num = (label: string, value: number, set: (v: number) => void, min: number, max: number, stepv: number, unit = "") => (
    <label className="row">
      {label}
      <input type="range" min={min} max={max} step={stepv} value={value} onChange={(ev) => { set(+ev.target.value); onChange(); }} />
      <code>{value}{unit}</code>
    </label>
  );
  return (
    <div className="settings">
      <label className="row">Hand
        <select value={o.hand} onChange={(ev) => { o.hand = ev.target.value as "Auto" | "Right" | "Left"; onChange(); }}>
          <option>Auto</option><option>Right</option><option>Left</option>
        </select>
      </label>
      {num("Height gain", p.heightGain, (v) => (p.heightGain = v), 1, 10, 0.5, "×")}
      {engine.source === "camera"
        ? num("Full tilt", engine.cameraTiltMax, (v) => (engine.cameraTiltMax = v), 20, 60, 1, "°")
        : num("Full tilt", p.tiltMaxDeg, (v) => (p.tiltMaxDeg = v), 20, 50, 1, "°")}
      {num("Deadzone", p.tiltDeadzoneDeg, (v) => (p.tiltDeadzoneDeg = v), 2, 15, 1, "°")}
      {num("Max speed", f.speed, (v) => (f.speed = v), 0.5, 5, 0.25, " m/s")}
      {num("Carried load", Math.round(f.payload * 1000), (v) => (f.payload = v / 1000), 0, 300, 10, " g")}
      {num("Steadiness", o.steadiness, (v) => (o.steadiness = v), 0.5, 3, 0.25, "×")}
    </div>
  );
}
