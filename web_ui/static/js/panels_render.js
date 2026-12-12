// Met à jour l'affichage (panneaux, boutons, vidéo) à partir de `state`.
// `renderAll()` est appelée à chaque nouvelle donnée du serveur et 4 fois par seconde.
import { drawFpsChart, drawReticleOverlay, drawTurretCompass } from "./canvas_drawing.js";
import { startLiveVideo, stopLiveVideo } from "./live_video.js";
import { el, runPanel, streamPanel } from "./dom_elements.js";
import { formatClock, formatDuration } from "./formatting.js";
import { state, STATE_LABELS, STREAM_URL } from "./state.js";
import { renderTurretPanel } from "./turret_panel.js";

const TRACKING_LABELS = { locked: "VERROUILLÉ", lost: "PERDU", searching: "RECHERCHE" };

const STREAM_URL_SHORT = STREAM_URL.replace(/^https?:\/\//, "");
const isActive = (s) => ["starting", "running", "stopping"].includes(s);

/** Les mesures sont-elles récentes (< 1,5 s) ? Sinon la pipeline ne produit plus rien. */
function isTelemetryLive() {
  const { run, telemetry } = state;
  return run.state === "running" && telemetry && telemetry.age_ms !== null && telemetry.age_ms < 1500;
}

function renderRunPanel() {
  const { run } = state;
  const status = run.state;
  runPanel.state.innerHTML = `<i class="dot ${status}"></i><span>${STATE_LABELS[status] || status}</span>`;
  runPanel.pipeline.textContent = run.pipeline || "—";
  runPanel.request.textContent = run.request || "—";
  runPanel.worker.textContent = run.worker ?? "—";
  runPanel.started.textContent = run.started
    ? `${formatClock(run.started)}  ·  ${formatDuration(Date.now() / 1000 - run.started)}` : "—";
  runPanel.updated.textContent = run.updated ? formatClock(run.updated) : "—";
  runPanel.output.textContent = isActive(status) || status === "preview" ? STREAM_URL_SHORT : "—";
  runPanel.udp.textContent = run.turret ? `udp://${run.turret}` : "disabled";
  runPanel.error.textContent = state.localError || run.error || "—";
}

function renderControls() {
  const status = state.run.state;
  const active = isActive(status);
  for (const key of ["model", "source", "mode", "decoder", "track", "conf", "nms"]) el[key].disabled = active;
  el.btnStart.disabled = active || !state.gotFirstSnapshot;
  el.btnStop.disabled = !(status === "starting" || status === "running" || status === "preview");
  el.btnPreview.disabled = active || !state.gotFirstSnapshot;
  el.btnPreview.textContent = status === "preview" ? "Stop stream" : "View stream";
  el.btnPreview.classList.toggle("on", status === "preview");
}

/** Branche / débranche la balise <img> sur le flux vidéo selon l'état. Retourne true si une image est visible. */
function renderVideoFeed() {
  const status = state.run.state;
  const wantFeed = ["starting", "running", "preview"].includes(status);
  if (wantFeed && !state.feedActive) { state.feedActive = true; startLiveVideo(); }
  if (!wantFeed && state.feedActive) { state.feedActive = false; stopLiveVideo(); }

  const hasImage = state.feedActive && state.frameWidth > 0;
  el.empty.hidden = hasImage;
  if (!hasImage) renderEmptyMessage(status);
  return hasImage;
}

/** Message affiché à la place de la vidéo quand il n'y a pas (encore) d'image. */
function renderEmptyMessage(status) {
  let title = "No live stream";
  let subtitle = "View stream shows the camera before starting the pipeline.";
  if (status === "preview") { title = "Connecting to camera…"; subtitle = "Opening the V4L2 device."; }
  if (status === "starting") {
    title = "Starting pipeline…";
    subtitle = el.model.value.endsWith(".onnx")
      ? "First run: TensorRT builds the engine from ONNX (2–5 min, see logs)."
      : "Loading TensorRT engine.";
  }
  if (status === "running") { title = "Waiting for frames…"; subtitle = "Pipeline is running; no stream received yet."; }
  if (status === "stopping") { title = "Stopping…"; subtitle = ""; }
  if (status === "error") { title = "Pipeline error"; subtitle = state.run.error || state.localError || "See logs."; }
  el.emptyTitle.textContent = title;
  el.emptySub.textContent = subtitle;
  el.emptyUrl.textContent = STREAM_URL_SHORT;
}

function renderStreamNumbers(live, hasImage) {
  const { telemetry } = state;
  el.footRight.textContent = live ? `${telemetry.w}×${telemetry.h}  ·  ${telemetry.fps.toFixed(1)} fps` : STREAM_URL_SHORT;
  el.hud.hidden = !(live && hasImage);
  if (live) el.hudCount.textContent = telemetry.n === 0 ? "NO TARGET" : `${telemetry.n} TARGET${telemetry.n > 1 ? "S" : ""}`;

  streamPanel.fps.textContent = live ? telemetry.fps.toFixed(1) : "—";
  streamPanel.interval.textContent = live && telemetry.frame_ms ? `${telemetry.frame_ms.toFixed(1)} ms` : "—";
  streamPanel.detections.textContent = live ? telemetry.n : "—";
  streamPanel.frames.textContent = telemetry && telemetry.frames ? telemetry.frames.toLocaleString("en-US") : "—";
}

/** Bandeau au-dessus de la vidéo : VERROUILLÉ / PERDU / RECHERCHE. */
function renderTrackingBanner(hasImage) {
  const tracking = state.tracking;
  const show = hasImage && state.run.state === "running" && tracking && tracking.state in TRACKING_LABELS;
  el.trackBanner.hidden = !show;
  if (!show) return;
  el.trackBanner.className = `track-banner ${tracking.state}`;
  el.trackState.textContent = TRACKING_LABELS[tracking.state];
  const parts = [];
  if (tracking.id !== null && tracking.id !== undefined) parts.push(`ID ${tracking.id}`);
  if (tracking.state === "locked") parts.push(`${tracking.for_s.toFixed(1)} s`);
  if (tracking.state === "lost") parts.push(`depuis ${tracking.since_s.toFixed(1)} s`);
  if (state.turret?.connected && state.turret.mode === "auto") parts.push("TOURELLE AUTO");
  el.trackDetail.textContent = parts.join("  ·  ");
}

export function renderAll() {
  renderRunPanel();
  renderControls();
  const hasImage = renderVideoFeed();
  const live = isTelemetryLive();
  renderStreamNumbers(live, hasImage);
  drawReticleOverlay(live ? state.telemetry.target : null);
  renderTrackingBanner(hasImage);
  renderTurretPanel();
  drawTurretCompass(live ? state.telemetry.target : null);
  drawFpsChart();
}
