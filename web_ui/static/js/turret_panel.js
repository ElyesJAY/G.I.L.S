// Panneau TOURELLE : arrêt d'urgence, modes (ARRÊT / MANUEL / SUIVI AUTO), onglets « État » et
// « Commande manuelle », retour en position initiale, angles.
// Le serveur (web_ui/turret_controller.py) pilote l'ESP32 ; ici on n'envoie que des intentions.
import { callApi } from "./api_client.js";
import { turretPanel as t } from "./dom_elements.js";
import { state } from "./state.js";

const KEY_BITS = { ArrowUp: 1, ArrowDown: 2, ArrowRight: 4, ArrowLeft: 8 };
const KEY_REFRESH_MS = 100; // le serveur relâche les touches après 350 ms sans confirmation

let keyboardKeys = 0;
let padKeys = 0;
let sending = false;
let pending = false;
let activeTab = null; // onglet affiché : "status" ou "manual" (au chargement : selon le mode)

const showError = (error) => { state.localError = error.message; };
const heldKeys = () => keyboardKeys | padKeys;
const isManual = () => state.turret?.mode === "manual";
const isTyping = () => {
  const active = document.activeElement;
  return active && ["INPUT", "SELECT", "TEXTAREA"].includes(active.tagName) && active.type !== "checkbox";
};

/** Angles de la cible par rapport à l'axe de la caméra, en degrés (+h = droite, +v = haut). */
export function targetAngles(target, telemetry, hfovDeg) {
  const tanHalfH = Math.tan((hfovDeg * Math.PI) / 360);
  const tanHalfV = tanHalfH * (telemetry.h && telemetry.w ? telemetry.h / telemetry.w : 9 / 16);
  return {
    h: (Math.atan(target.ex * tanHalfH) * 180) / Math.PI,
    v: (-Math.atan(target.ey * tanHalfV) * 180) / Math.PI,
  };
}

const signed = (value, digits = 0) => `${value >= 0 ? "+" : "−"}${Math.abs(value).toFixed(digits)}`;

// ---------------------------------------------------------------- envoi au serveur
/** Envoie les touches enfoncées ; une seule requête à la fois, la dernière valeur gagne. */
async function sendKeys() {
  pending = true;
  if (sending) return;
  sending = true;
  try {
    while (pending) {
      pending = false;
      await callApi("/api/turret/keys", { keys: heldKeys() });
    }
  } catch (error) {
    keyboardKeys = padKeys = 0;
    showError(error);
  } finally {
    sending = false;
  }
}

function releaseAllKeys() {
  if (!heldKeys()) return;
  keyboardKeys = padKeys = 0;
  sendKeys();
  renderPad();
}

function emergencyStop() {
  keyboardKeys = padKeys = 0;
  if (state.turret) state.turret.mode = "stop"; // affichage immédiat, le serveur confirme ensuite
  renderTurretPanel();
  callApi("/api/turret/estop", {}).catch(showError);
}

function setMode(mode) {
  keyboardKeys = padKeys = 0;
  if (mode === "manual") activeTab = "manual"; // MANUEL ouvre l'onglet des flèches
  callApi("/api/turret/mode", { mode })
    .then(() => { if (state.turret) state.turret.mode = mode; renderTurretPanel(); })
    .catch(showError);
}

function showTab(tab) {
  activeTab = tab;
  // L'onglet « Commande manuelle » passe la tourelle en manuel (le suivi auto s'arrête).
  if (tab === "manual" && state.turret?.connected && state.turret.mode !== "manual") setMode("manual");
  renderTurretPanel();
}

function goHome() {
  keyboardKeys = padKeys = 0;
  activeTab = "manual";
  callApi("/api/turret/home", {})
    .then(() => { if (state.turret) Object.assign(state.turret, { mode: "manual", homing: true }); renderTurretPanel(); })
    .catch(showError);
}

function pushSettings(settings) {
  callApi("/api/turret/settings", settings).catch(showError);
}

// ---------------------------------------------------------------- événements
export function setupTurretPanel() {
  t.estop.onclick = emergencyStop;
  for (const button of t.modes) button.onclick = () => setMode(button.dataset.mode);
  t.zero.onclick = () => callApi("/api/turret/zero", {}).catch(showError);
  t.home.onclick = goHome;
  for (const tab of t.tabs) tab.onclick = () => showTab(tab.dataset.tab);
  t.invertH.onchange = () => pushSettings({ invert_horizontal: t.invertH.checked });
  t.invertV.onchange = () => pushSettings({ invert_vertical: t.invertV.checked });
  t.speed.onchange = () => { pushSettings({ manual_speed: t.speed.value }); t.speed.blur(); };

  // Boutons fléchés : maintenir pour bouger
  for (const button of t.padButtons) {
    const bit = Number(button.dataset.key);
    const release = () => { if (padKeys & bit) { padKeys &= ~bit; sendKeys(); renderPad(); } };
    button.addEventListener("pointerdown", (event) => {
      if (!isManual()) return;
      button.setPointerCapture(event.pointerId);
      padKeys |= bit;
      sendKeys();
      renderPad();
    });
    for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) button.addEventListener(type, release);
  }

  // Clavier : flèches en mode manuel, Échap = arrêt d'urgence (dans tous les modes)
  window.addEventListener("keydown", (event) => {
    if (event.key === "Escape") { emergencyStop(); return; }
    const bit = KEY_BITS[event.key];
    if (!bit || !isManual() || isTyping()) return;
    event.preventDefault();
    if (keyboardKeys & bit) return;
    keyboardKeys |= bit;
    sendKeys();
    renderPad();
  });
  window.addEventListener("keyup", (event) => {
    const bit = KEY_BITS[event.key];
    if (!bit || !(keyboardKeys & bit)) return;
    keyboardKeys &= ~bit;
    sendKeys();
    renderPad();
  });
  window.addEventListener("blur", releaseAllKeys);
  document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAllKeys(); });

  // Confirme les touches tant qu'elles sont enfoncées (sinon le serveur arrête les moteurs)
  setInterval(() => { if (heldKeys()) sendKeys(); }, KEY_REFRESH_MS);
}

// ---------------------------------------------------------------- affichage
function renderPad() {
  for (const button of t.padButtons) button.classList.toggle("held", Boolean(heldKeys() & Number(button.dataset.key)));
}

export function renderTurretPanel() {
  const turret = state.turret;
  const connected = Boolean(turret?.connected);
  if (heldKeys() && !isManual()) { keyboardKeys = padKeys = 0; } // mode changé ailleurs (autre onglet, ARRÊT)

  const dotClass = connected ? "running" : turret?.enabled ? "starting" : "idle";
  const linkText = connected ? turret.port : turret?.error || "—";
  t.link.innerHTML = `<i class="dot ${dotClass}"></i><span></span>`;
  t.link.querySelector("span").textContent = connected ? linkText : `non connectée · ${linkText}`;
  t.link.title = linkText;

  t.estop.disabled = !turret?.enabled;
  for (const button of t.modes) {
    button.classList.toggle("active", connected && turret.mode === button.dataset.mode);
    button.disabled = !connected;
  }
  const manual = connected && turret.mode === "manual";
  if (activeTab === null && turret?.connected) activeTab = manual ? "manual" : "status";
  for (const tab of t.tabs) tab.classList.toggle("active", tab.dataset.tab === activeTab);
  t.statusPage.hidden = activeTab === "manual";
  t.manual.hidden = activeTab !== "manual";
  for (const button of t.padButtons) button.disabled = !manual;
  t.manualNote.className = `manual-note ${manual ? (turret.homing ? "busy" : "ok") : "off"}`;
  t.manualNote.textContent = !connected ? "Tourelle non connectée."
    : !manual ? "Flèches inactives : passer en MANUEL pour piloter."
    : turret.homing ? "Retour en position initiale… une flèche l'interrompt."
    : "Mode manuel : maintenir une flèche pour bouger.";
  t.zero.disabled = t.home.disabled = !connected;
  for (const input of [t.invertH, t.invertV, t.speed]) input.disabled = !connected;
  if (turret && document.activeElement !== t.speed) t.speed.value = turret.manual_speed;
  if (turret) { t.invertH.checked = turret.invert_horizontal; t.invertV.checked = turret.invert_vertical; }

  const positions = connected ? turret.positions : null;
  t.yaw.textContent = positions ? `${signed(positions.yaw_deg)}°  ·  ${positions.yaw} pas` : "—";
  t.pitch.textContent = positions ? `${positions.pitch_deg.toFixed(0)}°  ·  ${positions.pitch} pas` : "—";
  t.padPosition.textContent = positions ? `H ${signed(positions.yaw_deg)}°\nV ${positions.pitch_deg.toFixed(0)}°` : "—";

  const { telemetry } = state;
  const target = state.run.state === "running" && telemetry?.age_ms < 1500 ? telemetry.target : null;
  if (target && turret) {
    const angles = targetAngles(target, telemetry, turret.camera_hfov_deg);
    t.target.textContent = `${signed(angles.h, 1)}° H  ${signed(angles.v, 1)}° V`;
  } else {
    t.target.textContent = state.run.state === "running" ? "aucune" : "—";
  }

  const command = connected ? turret.command : null;
  t.command.textContent = command ? command.label + (command.deg_per_s ? `  ·  ~${command.deg_per_s}°/s` : "") : "—";
  renderPad();
}
