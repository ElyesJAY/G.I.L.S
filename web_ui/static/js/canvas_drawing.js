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

/**
 * Où une direction (yaw, pitch en degrés, repère de la tourelle) apparaît dans l'image, en ex / ey
 * (-1..+1 par rapport au centre, comme la cible de l'IA), quand la caméra vise (cameraYaw, cameraPitch).
 * Caméra sténopé de champ horizontal hfovDeg ; null si la direction est derrière la caméra.
 */
function imageOffsetOf(yaw, pitch, cameraYaw, cameraPitch, hfovDeg, aspect) {
  const rad = (degrees) => (degrees * Math.PI) / 180;
  const unit = (y, p) => [Math.cos(rad(p)) * Math.cos(rad(y)), Math.sin(rad(p)), Math.cos(rad(p)) * Math.sin(rad(y))];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const d = unit(yaw, pitch), forward = unit(cameraYaw, cameraPitch);
  const right = [-Math.sin(rad(cameraYaw)), 0, Math.cos(rad(cameraYaw))];
  const up = unit(cameraYaw, cameraPitch + 90);
  const depth = dot(d, forward);
  if (depth <= 0.05) return null;
  const tanHalfH = Math.tan(rad(hfovDeg / 2));
  return { ex: dot(d, right) / depth / tanHalfH, ey: (-dot(d, up) / depth / tanHalfH) * aspect };
}

/** Réticule au centre de la vidéo + ligne vers la cible (si détectée) + marqueurs du suivi de l'ESP32. */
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

  drawEsp32Tracking(g, centerX, centerY, imageWidth, imageHeight, aspect);
}

/**
 * Suivi auto de l'ESP32, en ambre (--warn) : point = la cible telle que l'ESP32 la voit (elle doit
 * recouvrir la cible de l'IA ; un décalage dans le sens du mouvement trahit une latence mal réglée),
 * anneau pointillé = la direction qu'il vise, prédiction comprise.
 */
function drawEsp32Tracking(g, centerX, centerY, imageWidth, imageHeight, aspect) {
  const turret = state.turret;
  const positions = turret?.connected && turret.mode === "auto" ? turret.positions : null;
  if (!positions) return;
  const toPixels = (direction) => {
    const offset = direction && imageOffsetOf(direction.yaw_deg, direction.pitch_deg, positions.yaw_deg,
                                              positions.pitch_deg, turret.camera_hfov_deg, aspect);
    if (!offset || Math.abs(offset.ex) > 1 || Math.abs(offset.ey) > 1) return null;
    return [centerX + offset.ex * (imageWidth / 2), centerY + offset.ey * (imageHeight / 2)];
  };
  const amber = cssColor("--warn");
  const detection = toPixels(turret.detection);
  if (detection) {
    g.fillStyle = amber;
    g.beginPath(); g.arc(detection[0], detection[1], 3.5, 0, Math.PI * 2); g.fill();
  }
  const aim = toPixels(turret.aim);
  if (aim) {
    g.strokeStyle = amber;
    g.lineWidth = 1.5;
    g.setLineDash([4, 3]);
    g.beginPath(); g.arc(aim[0], aim[1], 11, 0, Math.PI * 2); g.stroke();
    g.setLineDash([]);
    g.font = `10px ${cssColor("--mono")}`;
    g.fillStyle = amber;
    g.textAlign = "left";
    g.fillText("visée", aim[0] + 14, aim[1] + 14);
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

  // Suivi auto de l'ESP32 : direction visée, prédiction comprise (ambre, pointillés)
  if (turret.mode === "auto" && turret.aim) {
    const [ax, ay] = point(turret.aim.yaw_deg, radius);
    g.strokeStyle = cssColor("--warn");
    g.lineWidth = 1.5;
    g.setLineDash([3, 3]);
    g.beginPath(); g.moveTo(cx, cy); g.lineTo(ax, ay); g.stroke();
    g.setLineDash([]);
  }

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
