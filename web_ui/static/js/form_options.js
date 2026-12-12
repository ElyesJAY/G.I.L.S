// Remplit et lit le formulaire de gauche : modèles, caméras, résolutions.
import { callApi } from "./api_client.js";
import { el } from "./dom_elements.js";
import { loadSettings } from "./saved_settings.js";

/** Remplit un menu déroulant. `selectedValue` est re-sélectionné s'il existe encore dans la liste. */
export function fillSelect(select, items, placeholder, selectedValue) {
  select.innerHTML = "";
  if (!items.length) { select.add(new Option(placeholder, "")); return; }
  if (placeholder && select === el.source) select.add(new Option(placeholder, ""));
  items.forEach((item) => select.add(new Option(item.label, item.value)));
  if (selectedValue && [...select.options].some((o) => o.value === selectedValue)) select.value = selectedValue;
}

const asModelItems = (models) => models.map((m) => ({ value: m.id, label: m.label }));
const asCameraItems = (cameras) => cameras.map((c) => ({ value: c.device, label: c.label }));

/** Premier chargement de la page : remplit les menus et restaure les réglages sauvegardés. */
export async function loadFormOptions() {
  const saved = loadSettings();
  const options = await callApi("/api/options");
  fillSelect(el.model, asModelItems(options.models), "No model", saved.model);
  fillSelect(el.source, asCameraItems(options.sources), "Choose a source", saved.source);
  if (!el.source.value && options.sources.length === 1) el.source.value = options.sources[0].device;

  for (const key of ["decoder", "track", "conf", "nms", "thost", "tport"]) {
    if (saved[key] !== undefined) el[key].value = saved[key];
  }
  el.reticle.checked = saved.reticle !== false;
  await loadCameraModes(saved.mode);
}

/** Liste les résolutions / cadences de la caméra sélectionnée. */
export async function loadCameraModes(keepValue) {
  const device = el.source.value;
  let modes = [{ w: 1920, h: 1080, fps: 30 }];
  if (device) {
    try { modes = (await callApi(`/api/formats?device=${encodeURIComponent(device)}`)).formats; } catch { /* garde la liste par défaut */ }
    if (!device.startsWith("file:")) modes = modes.filter((m) => m.fps === 30);
    if (!modes.length) modes = [{ w: 1920, h: 1080, fps: 30 }];
  }
  fillSelect(
    el.mode,
    modes.map((m) => ({ value: `${m.w}x${m.h}@${m.fps}`, label: `${m.w}×${m.h}  ·  ${m.fps} fps` })),
    "",
    keepValue || el.mode.value,
  );
}

// ---- Détection automatique des caméras branchées après le chargement de la page
let lastCameraListJson = "";

export async function refreshCameraList() {
  if (document.activeElement === el.source) return; // ne pas perturber le menu quand l'utilisateur l'ouvre
  try {
    const options = await callApi("/api/options");
    const json = JSON.stringify(options.sources);
    if (json === lastCameraListJson) return;
    const isFirstCheck = lastCameraListJson === "";
    lastCameraListJson = json;
    if (isFirstCheck) return; // la première liste vient déjà d'être remplie par loadFormOptions()

    const current = el.source.value;
    fillSelect(el.source, asCameraItems(options.sources), "Choose a source", current);
    if (el.source.value !== current) await loadCameraModes();
  } catch { /* serveur occupé: on réessaie au prochain tour */ }
}

/** Lit le formulaire et construit la requête envoyée à /api/start ou /api/preview. */
export function readFormParameters() {
  const [size, fps] = el.mode.value.split("@");
  const [width, height] = size.split("x").map(Number);
  return {
    model: el.model.value, device: el.source.value, width, height, fps: Number(fps),
    decoder: el.decoder.value, track: el.track.value === "1",
    conf: Number(el.conf.value), nms_iou: Number(el.nms.value),
    turret_host: el.thost.value.trim(), turret_port: Number(el.tport.value) || 5005,
  };
}
