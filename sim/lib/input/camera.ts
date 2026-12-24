// MediaPipe Hand Landmarker on the webcam, feeding the virtual IMU. Runs in the browser only.

import type { HandLandmarker, HandLandmarkerResult } from "@mediapipe/tasks-vision";
import { asset } from "../assets.ts";
import type { HandFrame, Handedness } from "./virtualImu.ts";

// Google's published hand model (float16, about 7.8 MB), fetched by the browser on first use.
const MODEL = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task";

export interface CameraHandle {
  video: HTMLVideoElement;
  stop: () => void;
}

const BONES = [[0, 1], [1, 2], [2, 3], [3, 4], [0, 5], [5, 6], [6, 7], [7, 8], [5, 9], [9, 10], [10, 11], [11, 12],
  [9, 13], [13, 14], [14, 15], [15, 16], [13, 17], [17, 18], [18, 19], [19, 20], [0, 17]];

// Fingers pointing at the camera look unusual to the tracker: at its default of 0.5 it keeps dropping the hand.
// Below about 0.2 it holds on to wrong ones.
const CONFIDENCE = { minHandDetectionConfidence: 0.3, minHandPresenceConfidence: 0.3, minTrackingConfidence: 0.3 };

export async function startCamera(
  onFrame: (time: number, f: HandFrame | null) => void,
  overlay: HTMLCanvasElement | null,
): Promise<CameraHandle> {
  const { FilesetResolver, HandLandmarker } = await import("@mediapipe/tasks-vision");
  const fileset = await FilesetResolver.forVisionTasks(asset("/mediapipe/wasm"));
  let lm: HandLandmarker;
  try {
    lm = await HandLandmarker.createFromOptions(fileset, {
      baseOptions: { modelAssetPath: MODEL, delegate: "GPU" }, runningMode: "VIDEO", numHands: 1, ...CONFIDENCE,
    });
  } catch {
    lm = await HandLandmarker.createFromOptions(fileset, {
      baseOptions: { modelAssetPath: MODEL, delegate: "CPU" }, runningMode: "VIDEO", numHands: 1, ...CONFIDENCE,
    });
  }
  const stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480, facingMode: "user" } });
  const video = document.createElement("video");
  video.playsInline = true;
  video.muted = true;
  video.srcObject = stream;
  await video.play();

  let running = true;
  let last = -1;
  const ctx = overlay?.getContext("2d") ?? null;
  const loop = () => {
    if (!running) return;
    if (video.readyState >= 2 && video.currentTime !== last) {
      last = video.currentTime;
      const now = performance.now();
      const r = lm.detectForVideo(video, now);
      onFrame(now / 1000, toFrame(r, now / 1000, video.videoWidth / video.videoHeight));
      if (ctx && overlay) draw(ctx, overlay, video, r);
    }
    requestAnimationFrame(loop);
  };
  requestAnimationFrame(loop);
  return {
    video,
    stop: () => {
      running = false;
      stream.getTracks().forEach((t) => t.stop());
      lm.close();
    },
  };
}

function toFrame(r: HandLandmarkerResult, time: number, aspect: number): HandFrame | null {
  const image = r.landmarks?.[0], side = r.handedness?.[0]?.[0];
  if (!image) return null;
  return { time, image, aspect, label: side?.categoryName as Handedness | undefined, score: side?.score };
}

function draw(ctx: CanvasRenderingContext2D, c: HTMLCanvasElement, video: HTMLVideoElement, r: HandLandmarkerResult) {
  const W = c.width, H = c.height;
  ctx.save();
  ctx.translate(W, 0);
  ctx.scale(-1, 1); // a mirror: move your hand right, it moves right
  ctx.drawImage(video, 0, 0, W, H);
  const p = r.landmarks?.[0];
  if (p) {
    ctx.strokeStyle = "#4fc3f7";
    ctx.lineWidth = 2;
    for (const [a, b] of BONES) {
      ctx.beginPath();
      ctx.moveTo(p[a].x * W, p[a].y * H);
      ctx.lineTo(p[b].x * W, p[b].y * H);
      ctx.stroke();
    }
    ctx.fillStyle = "#ff8a65";
    for (const i of [0, 5, 9, 17]) {
      ctx.beginPath();
      ctx.arc(p[i].x * W, p[i].y * H, 4, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  ctx.restore();
}
