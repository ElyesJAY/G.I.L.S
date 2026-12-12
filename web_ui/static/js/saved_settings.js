// Mémorise les réglages du formulaire dans le navigateur (localStorage) pour les retrouver au rechargement.
import { el } from "./dom_elements.js";
import { SETTINGS_STORAGE_KEY } from "./state.js";

export function saveSettings() {
  const settings = {
    model: el.model.value, source: el.source.value, mode: el.mode.value, decoder: el.decoder.value,
    track: el.track.value, conf: el.conf.value, nms: el.nms.value, thost: el.thost.value, tport: el.tport.value,
    reticle: el.reticle.checked,
  };
  localStorage.setItem(SETTINGS_STORAGE_KEY, JSON.stringify(settings));
}

export function loadSettings() {
  try { return JSON.parse(localStorage.getItem(SETTINGS_STORAGE_KEY)) || {}; } catch { return {}; }
}
