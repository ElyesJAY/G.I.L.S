// Affiche /stream.mjpg en ne dessinant QUE la dernière image reçue.
// La balise <img> jouait les JPEG dans l'ordre et le retard grandissait.
import { el } from "./dom_elements.js";
import { state } from "./state.js";

let abort = null;

export function startLiveVideo() {
  if (abort) return;
  abort = new AbortController();
  consume(abort.signal);
}

export function stopLiveVideo() {
  if (abort) abort.abort();
  abort = null;
  state.frameWidth = 0;
  state.frameHeight = 0;
  const g = el.feed.getContext("2d");
  g.clearRect(0, 0, el.feed.width, el.feed.height);
}

async function consume(signal) {
  let response;
  try {
    response = await fetch(`/stream.mjpg?t=${Date.now()}`, { signal });
  } catch {
    return;
  }
  const reader = response.body.getReader();
  let buffer = new Uint8Array(0);
  let latest = null;
  let decoding = false;

  const drawLatest = async () => {
    if (decoding || !latest) return;
    decoding = true;
    const jpeg = latest;
    latest = null;
    try {
      const bitmap = await createImageBitmap(new Blob([jpeg], { type: "image/jpeg" }));
      state.frameWidth = bitmap.width;
      state.frameHeight = bitmap.height;
      paint(bitmap);
      bitmap.close();
    } catch { /* image tronquée */ }
    decoding = false;
    if (latest) drawLatest();
  };

  try {
    while (!signal.aborted) {
      const { value, done } = await reader.read();
      if (done) break;
      buffer = concat(buffer, value);
      const found = takeLastJpeg(buffer);
      buffer = found.rest;
      if (found.jpeg) {
        latest = found.jpeg;
        drawLatest();
      }
    }
  } catch { /* arrêt demandé */ }
}

function paint(bitmap) {
  const canvas = el.feed;
  const ratio = window.devicePixelRatio || 1;
  const viewW = canvas.clientWidth;
  const viewH = canvas.clientHeight;
  const pxW = Math.round(viewW * ratio);
  const pxH = Math.round(viewH * ratio);
  if (canvas.width !== pxW || canvas.height !== pxH) {
    canvas.width = pxW;
    canvas.height = pxH;
  }
  const g = canvas.getContext("2d");
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, viewW, viewH);
  const aspect = bitmap.width / bitmap.height;
  let w = viewW;
  let h = viewW / aspect;
  if (h > viewH) { h = viewH; w = viewH * aspect; }
  g.drawImage(bitmap, (viewW - w) / 2, (viewH - h) / 2, w, h);
}

/** Garde uniquement le dernier JPEG complet du tampon. */
function takeLastJpeg(buffer) {
  let start = -1;
  let last = null;
  let consumed = 0;
  for (let i = 0; i + 1 < buffer.length; i++) {
    if (buffer[i] === 0xff && buffer[i + 1] === 0xd8) start = i;
    if (start >= 0 && buffer[i] === 0xff && buffer[i + 1] === 0xd9) {
      last = buffer.slice(start, i + 2);
      consumed = i + 2;
      start = -1;
    }
  }
  const rest = start >= 0 ? buffer.slice(start) : buffer.slice(consumed);
  return { jpeg: last, rest };
}

function concat(a, b) {
  if (!a.length) return b;
  const out = new Uint8Array(a.length + b.length);
  out.set(a, 0);
  out.set(b, a.length);
  return out;
}
