// Dessins sur les <canvas> : réticule par-dessus la vidéo, boussole de la tourelle, courbe des FPS.
import { el, turretPanel } from "./dom_elements.js";
import { state } from "./state.js";
import { targetAngles } from "./turret_panel.js";

const cssColor = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

/** Prépare un canvas (netteté sur écrans Retina) et retourne son contexte de dessin et sa taille. */
function prepareCanvas(canvas) {
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const g = canvas.getContext("2d");
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, width, height);
  return { g, width, height };
}

/** Réticule au centre de la vidéo + ligne vers la cible (si détectée) + zone morte du suivi auto. */
export function drawReticleOverlay(target) {
  const { g, width, height } = prepareCanvas(el.overlay);
  if (!el.reticle.checked || !state.feedActive || !state.frameWidth) return;

  // Zone réellement occupée par l'image (affichée en "contain")
  const aspect = state.frameWidth / state.frameHeight;
  let imageWidth = width, imageHeight = width / aspect;
  if (imageHeight > height) { imageHeight = height; imageWidth = height * aspect; }
  const centerX = (width - imageWidth) / 2 + imageWidth / 2;
  const centerY = (height - imageHeight) / 2 + imageHeight / 2;

  g.strokeStyle = "rgba(77,178,214,.55)";
  g.lineWidth = 1;
  g.beginPath();
  g.moveTo(centerX - 26, centerY); g.lineTo(centerX - 8, centerY); g.moveTo(centerX + 8, centerY); g.lineTo(centerX + 26, centerY);
  g.moveTo(centerX, centerY - 26); g.lineTo(centerX, centerY - 8); g.moveTo(centerX, centerY + 8); g.lineTo(centerX, centerY + 26);
  g.stroke();
  g.beginPath(); g.arc(centerX, centerY, 3, 0, Math.PI * 2); g.stroke();

  // Zone morte du suivi auto : tant que la cible est dedans, la tourelle ne bouge pas
  const turret = state.turret;
  if (turret?.connected && turret.mode === "auto") {
    const halfW = (turret.auto_dead_zone * imageWidth) / 2, halfH = (turret.auto_dead_zone * imageHeight) / 2;
    g.strokeStyle = "rgba(95,208,138,.45)";
    g.setLineDash([3, 5]);
    g.strokeRect(centerX - halfW, centerY - halfH, halfW * 2, halfH * 2);
    g.setLineDash([]);
  }

  if (target && state.run.state === "running") {
    // ex / ey sont entre -1 et +1 par rapport au centre de l'image : c'est l'erreur que la tourelle corrige
    const targetX = centerX + target.ex * (imageWidth / 2);
    const targetY = centerY + target.ey * (imageHeight / 2);
    const color = state.tracking?.state === "locked" ? cssColor("--ok") : cssColor("--accent");
    g.strokeStyle = color;
    g.lineWidth = 1.5;
    g.setLineDash([5, 4]);
    g.beginPath(); g.moveTo(centerX, centerY); g.lineTo(targetX, targetY); g.stroke();
    g.setLineDash([]);
    g.beginPath(); g.arc(targetX, targetY, 6, 0, Math.PI * 2); g.stroke();

    const sign = (v) => (v >= 0 ? "+" : "−") + Math.abs(v).toFixed(2);
    g.font = `10px ${cssColor("--mono")}`;
    g.fillStyle = color;
    g.textAlign = targetX > centerX ? "left" : "right";
    g.fillText(`ex ${sign(target.ex)}  ey ${sign(target.ey)}`, targetX + (targetX > centerX ? 10 : -10), targetY - 8);
  }
}

/** Vue de dessus de la tourelle : 0° = position de départ, champ de la caméra, direction de la cible. */
export function drawTurretCompass(target) {
  const { g, width, height } = prepareCanvas(turretPanel.radar);
  const cx = width / 2, cy = height / 2, radius = Math.min(width, height) / 2 - 12;
  const point = (bearing, distance) => {
    const a = (bearing * Math.PI) / 180;
    return [cx + distance * Math.sin(a), cy - distance * Math.cos(a)];
  };
  const canvasAngle = (bearing) => ((bearing - 90) * Math.PI) / 180;

  g.strokeStyle = cssColor("--line-2");
  g.lineWidth = 1;
  g.beginPath(); g.arc(cx, cy, radius, 0, Math.PI * 2); g.stroke();
  for (let bearing = 0; bearing < 360; bearing += 45) {
    const [x1, y1] = point(bearing, radius - (bearing % 90 ? 3 : 6));
    const [x2, y2] = point(bearing, radius);
    g.beginPath(); g.moveTo(x1, y1); g.lineTo(x2, y2); g.stroke();
  }
  g.font = `8px ${cssColor("--mono")}`;
  g.fillStyle = cssColor("--label");
  g.textAlign = "center";
  g.fillText("0°", cx, cy - radius - 3);

  const turret = state.turret;
  const positions = turret?.connected ? turret.positions : null;
  if (!positions) {
    g.fillStyle = cssColor("--muted");
    g.fillText("—", cx, cy + 3);
    return;
  }

  // Champ de la caméra (cône) et direction de la tourelle
  const heading = positions.yaw_deg, halfFov = turret.camera_hfov_deg / 2;
  g.fillStyle = "rgba(77,178,214,.16)";
  g.beginPath(); g.moveTo(cx, cy); g.arc(cx, cy, radius, canvasAngle(heading - halfFov), canvasAngle(heading + halfFov)); g.closePath(); g.fill();
  g.strokeStyle = cssColor("--accent");
  g.lineWidth = 1.5;
  const [hx, hy] = point(heading, radius);
  g.beginPath(); g.moveTo(cx, cy); g.lineTo(hx, hy); g.stroke();

  if (target) {
    const bearing = heading + targetAngles(target, state.telemetry, turret.camera_hfov_deg).h;
    const [tx, ty] = point(bearing, radius * 0.72);
    g.fillStyle = state.tracking?.state === "locked" ? cssColor("--ok") : cssColor("--warn");
    g.beginPath(); g.arc(tx, ty, 4, 0, Math.PI * 2); g.fill();
  }
  g.fillStyle = cssColor("--text-2");
  g.beginPath(); g.arc(cx, cy, 2, 0, Math.PI * 2); g.fill();
}

/** Courbe des images par seconde (les 45 dernières secondes). */
export function drawFpsChart() {
  const { g, width, height } = prepareCanvas(el.fpsChart);
  const history = state.fpsHistory;
  if (history.length < 2) return;
  const maxFps = Math.max(35, ...history.map((p) => p.v));
  g.strokeStyle = cssColor("--ok");
  g.lineWidth = 1.3;
  g.beginPath();
  history.forEach((point, i) => {
    const x = (i / (history.length - 1)) * width;
    const y = height - 3 - (point.v / maxFps) * (height - 6);
    i ? g.lineTo(x, y) : g.moveTo(x, y);
  });
  g.stroke();
}
