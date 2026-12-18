import * as THREE from 'three';
import { toCommand, handSize, extendedFingers, isPinch } from './gestures.js';

// ---------- Scene ----------
const container = document.getElementById('scene');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
container.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0f1115);
scene.fog = new THREE.Fog(0x0f1115, 30, 90);

const camera = new THREE.PerspectiveCamera(60, innerWidth / innerHeight, 0.1, 200);
scene.add(new THREE.HemisphereLight(0xbfd4ff, 0x202020, 1.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(10, 20, 8);
scene.add(sun);

const grid = new THREE.GridHelper(200, 200, 0x3a4250, 0x1e232c);
scene.add(grid);
// A few markers to give a sense of motion.
for (let i = 0; i < 30; i++) {
  const h = 0.5 + Math.random() * 3;
  const m = new THREE.Mesh(new THREE.BoxGeometry(0.6, h, 0.6), new THREE.MeshStandardMaterial({ color: 0x2b3442 }));
  m.position.set((Math.random() - 0.5) * 60, h / 2, (Math.random() - 0.5) * 60);
  scene.add(m);
}

// ---------- Drone model ----------
function buildDrone() {
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.12, 0.5), new THREE.MeshStandardMaterial({ color: 0x4fc3f7 }));
  g.add(body);
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.08, 0.2, 12), new THREE.MeshStandardMaterial({ color: 0xff7043 }));
  nose.rotation.x = -Math.PI / 2;
  nose.position.set(0, 0, -0.32);
  g.add(nose);
  const armMat = new THREE.MeshStandardMaterial({ color: 0x222831 });
  const propMat = new THREE.MeshStandardMaterial({ color: 0xcfd8dc, transparent: true, opacity: 0.6 });
  const props = [];
  for (const [x, z] of [[1, 1], [-1, 1], [1, -1], [-1, -1]]) {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.05, 0.75), armMat);
    arm.position.set(x * 0.25, 0, z * 0.25);
    arm.rotation.y = Math.atan2(x, z);
    g.add(arm);
    const prop = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.01, 0.05), propMat);
    prop.position.set(x * 0.5, 0.08, z * 0.5);
    g.add(prop);
    props.push(prop);
  }
  return { group: g, props };
}
const drone = buildDrone();
scene.add(drone.group);

// ---------- Flight state ----------
const MAX_SPEED = 6;     // m/s horizontal
const MAX_CLIMB = 3;     // m/s vertical
const MAX_YAW = 1.8;     // rad/s
const RESPONSE = 3;      // 1/s, how fast velocity follows the command

const state = {
  pos: new THREE.Vector3(0, 0, 0),
  vel: new THREE.Vector3(),
  yaw: 0,
  yawRate: 0,
  armed: false,
  rotor: 0,
};

function toggleArmed() {
  state.armed = !state.armed;
  if (state.armed && state.pos.y < 0.5) state.vel.y = 2; // hop up on takeoff
}

// ---------- Keyboard input ----------
const keys = new Set();
addEventListener('keydown', (e) => {
  if (e.code === 'Space') { toggleArmed(); e.preventDefault(); return; }
  keys.add(e.code);
});
addEventListener('keyup', (e) => keys.delete(e.code));

function keyboardCommand() {
  const k = (c) => (keys.has(c) ? 1 : 0);
  return {
    mode: keys.size ? 'fly' : 'none',
    pitch: k('KeyW') - k('KeyS'),
    roll: k('KeyD') - k('KeyA'),
    throttle: k('ArrowUp') - k('ArrowDown'),
    yaw: k('ArrowLeft') - k('ArrowRight'),
  };
}

// ---------- Hand tracking ----------
const video = document.getElementById('video');
const overlay = document.getElementById('overlay');
const octx = overlay.getContext('2d');
let landmarker = null;
let landmarks = null;
let baseSize = null;
let pinchSince = null;
let lastVideoTime = -1;

async function enableHands() {
  const btn = document.getElementById('camBtn');
  btn.disabled = true;
  btn.textContent = 'Loading hand model…';
  try {
    const { FilesetResolver, HandLandmarker } = await import('@mediapipe/tasks-vision');
    const fileset = await FilesetResolver.forVisionTasks('https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/wasm');
    landmarker = await HandLandmarker.createFromOptions(fileset, {
      baseOptions: {
        modelAssetPath: 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task',
        delegate: 'GPU',
      },
      runningMode: 'VIDEO',
      numHands: 1,
    });
    video.srcObject = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480 } });
    await video.play();
    document.getElementById('cam').hidden = false;
    document.getElementById('calBtn').hidden = false;
    document.getElementById('input').textContent = 'hand + keyboard';
    btn.hidden = true;
  } catch (err) {
    console.error(err);
    btn.disabled = false;
    btn.textContent = 'Camera unavailable – retry';
  }
}
document.getElementById('camBtn').addEventListener('click', enableHands);
document.getElementById('calBtn').addEventListener('click', () => { baseSize = null; });

const BONES = [[0,1],[1,2],[2,3],[3,4],[0,5],[5,6],[6,7],[7,8],[5,9],[9,10],[10,11],[11,12],
  [9,13],[13,14],[14,15],[15,16],[13,17],[17,18],[18,19],[19,20],[0,17]];

function trackHand(now) {
  if (!landmarker || video.readyState < 2 || video.currentTime === lastVideoTime) return;
  lastVideoTime = video.currentTime;
  const res = landmarker.detectForVideo(video, now);
  landmarks = res.landmarks?.[0] ?? null;

  // Calibrate neutral depth the first time an open palm is seen.
  if (landmarks && baseSize === null && extendedFingers(landmarks) >= 4 && !isPinch(landmarks)) {
    baseSize = handSize(landmarks);
  }

  // Draw mirrored preview + skeleton.
  const W = overlay.width, H = overlay.height;
  octx.save();
  octx.translate(W, 0); octx.scale(-1, 1);
  octx.drawImage(video, 0, 0, W, H);
  if (landmarks) {
    octx.strokeStyle = '#4fc3f7'; octx.lineWidth = 2;
    for (const [a, b] of BONES) {
      octx.beginPath();
      octx.moveTo(landmarks[a].x * W, landmarks[a].y * H);
      octx.lineTo(landmarks[b].x * W, landmarks[b].y * H);
      octx.stroke();
    }
  }
  octx.restore();
  // Neutral box guide.
  octx.strokeStyle = 'rgba(255,255,255,.35)';
  octx.strokeRect(W * 0.46, H * 0.46, W * 0.08, H * 0.08);
}

// ---------- HUD ----------
const $ = (id) => document.getElementById(id);
const axesEl = $('axes');
const AXES = ['throttle', 'roll', 'pitch', 'yaw'];
axesEl.innerHTML = AXES.map((a) => `<div class="row muted"><span>${a}</span><span id="v-${a}">0.00</span></div><div class="bar"><i id="b-${a}"></i></div>`).join('');

function updateHud(cmd) {
  $('mode').textContent = cmd.mode;
  $('armed').textContent = state.armed ? 'flying' : (state.pos.y > 0.01 ? 'landing' : 'landed');
  $('alt').textContent = `${state.pos.y.toFixed(1)} m`;
  $('spd').textContent = `${Math.hypot(state.vel.x, state.vel.z).toFixed(1)} m/s`;
  for (const a of AXES) {
    const v = cmd[a] ?? 0;
    $(`v-${a}`).textContent = v.toFixed(2);
    const bar = $(`b-${a}`);
    bar.style.left = `${50 + Math.min(0, v) * 50}%`;
    bar.style.width = `${Math.abs(v) * 50}%`;
  }
}

// ---------- Main loop ----------
let last = performance.now();
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;

  trackHand(now);
  let cmd = keyboardCommand();
  if (cmd.mode === 'none' && landmarker) {
    cmd = toCommand(landmarks, baseSize);
    // Pinch held for 0.6 s toggles takeoff / land.
    if (cmd.pinch) {
      pinchSince ??= now;
      if (now - pinchSince > 600) { toggleArmed(); pinchSince = Infinity; }
    } else {
      pinchSince = null;
    }
  }

  // Velocity setpoints in the drone's body frame -> world frame.
  const target = new THREE.Vector3();
  let targetYawRate = 0;
  if (state.armed && cmd.mode === 'fly') {
    const fwd = new THREE.Vector3(-Math.sin(state.yaw), 0, -Math.cos(state.yaw));
    const right = new THREE.Vector3(Math.cos(state.yaw), 0, -Math.sin(state.yaw));
    target.addScaledVector(fwd, cmd.pitch * MAX_SPEED)
      .addScaledVector(right, cmd.roll * MAX_SPEED);
    target.y = cmd.throttle * MAX_CLIMB;
    targetYawRate = cmd.yaw * MAX_YAW;
  } else if (!state.armed) {
    target.y = state.pos.y > 0 ? -1.5 : 0; // auto-land
  }
  // 'hold' / 'none' while armed -> target stays zero = hover.

  const k = 1 - Math.exp(-RESPONSE * dt);
  state.vel.lerp(target, k);
  state.yawRate += (targetYawRate - state.yawRate) * k;
  state.yaw += state.yawRate * dt;
  state.pos.addScaledVector(state.vel, dt);
  if (state.pos.y <= 0) { state.pos.y = 0; if (state.vel.y < 0) state.vel.y = 0; if (!state.armed) state.vel.set(0, 0, 0); }

  // Visuals: tilt with acceleration-ish body velocity.
  const g = drone.group;
  g.position.copy(state.pos).add(new THREE.Vector3(0, 0.1, 0));
  const fwdV = -(state.vel.x * Math.sin(state.yaw) + state.vel.z * Math.cos(state.yaw));
  const rightV = state.vel.x * Math.cos(state.yaw) - state.vel.z * Math.sin(state.yaw);
  g.rotation.set(0, 0, 0);
  g.rotateY(state.yaw);
  g.rotateX(-fwdV / MAX_SPEED * 0.35);
  g.rotateZ(-rightV / MAX_SPEED * 0.35);
  const spin = state.armed || state.pos.y > 0 ? 40 : 0;
  state.rotor += spin * dt;
  drone.props.forEach((p, i) => (p.rotation.y = state.rotor * (i % 2 ? 1 : -1)));

  // Chase camera.
  const behind = new THREE.Vector3(Math.sin(state.yaw), 0, Math.cos(state.yaw)).multiplyScalar(4);
  camera.position.lerp(state.pos.clone().add(behind).add(new THREE.Vector3(0, 2, 0)), 1 - Math.exp(-4 * dt));
  camera.lookAt(state.pos.x, state.pos.y + 0.4, state.pos.z);

  updateHud(cmd);
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}
camera.position.set(0, 2, 4);
requestAnimationFrame(frame);

addEventListener('resize', () => {
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
});

// Exposed for debugging / tests.
window.__sim = { state, toggleArmed };
