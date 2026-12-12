// Connexion "en direct" au serveur (Server-Sent Events) : reçoit l'état ~10 fois par seconde.
import { el } from "./dom_elements.js";
import { renderAll } from "./panels_render.js";
import { state } from "./state.js";

const FPS_SAMPLE_INTERVAL_MS = 500;
const FPS_HISTORY_LENGTH = 90; // 90 points x 0,5 s = 45 s de courbe
const MAX_LOG_LINES = 300;

export function connectToLiveEvents() {
  const events = new EventSource("/api/events");
  events.onmessage = (event) => {
    const snapshot = JSON.parse(event.data);
    state.gotFirstSnapshot = true;
    state.run = snapshot.run;
    state.telemetry = snapshot.tel;
    state.tracking = snapshot.tracking ?? null;
    state.turret = snapshot.turret ?? null;
    recordFpsSample();
    if (snapshot.logs.length) appendLogLines(snapshot.logs);
    renderAll();
  };
  events.onerror = () => { state.gotFirstSnapshot = false; showConnectionStatus(false); };
  events.onopen = () => showConnectionStatus(true);
}

function showConnectionStatus(online) {
  el.connection.querySelector(".dot").className = "dot " + (online ? "running" : "idle");
  el.connection.querySelector("b").textContent = online ? "ONLINE" : "OFFLINE";
}

/** Ajoute un point à la courbe FPS (au plus 2 par seconde). */
function recordFpsSample() {
  const now = performance.now();
  if (now - state.lastFpsSampleAt <= FPS_SAMPLE_INTERVAL_MS) return;
  const { run, telemetry } = state;
  const live = run.state === "running" && telemetry.age_ms !== null && telemetry.age_ms < 1500;
  state.fpsHistory.push({ t: now, v: live ? telemetry.fps : 0 });
  state.lastFpsSampleAt = now;
  while (state.fpsHistory.length > FPS_HISTORY_LENGTH) state.fpsHistory.shift();
}

function appendLogLines(lines) {
  if (state.logLineCount === 0) el.log.innerHTML = ""; // enlève "En attente du démon."
  const wasAtBottom = el.log.scrollTop + el.log.clientHeight >= el.log.scrollHeight - 24;
  for (const line of lines) {
    const row = document.createElement("div");
    row.className = "log-line" + (/error|traceback|failed|erreur/i.test(line) ? " bad" : "");
    row.textContent = line;
    el.log.appendChild(row);
    state.logLineCount++;
  }
  while (el.log.childElementCount > MAX_LOG_LINES) el.log.firstChild.remove();
  if (wasAtBottom) el.log.scrollTop = el.log.scrollHeight; // suit les nouveaux logs sauf si l'utilisateur a remonté
}
