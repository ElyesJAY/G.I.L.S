// Réactions aux actions de l'utilisateur : boutons Start / Stop / Visualiser, changements du formulaire.
import { callApi } from "./api_client.js";
import { el } from "./dom_elements.js";
import { loadCameraModes, readFormParameters, refreshCameraList } from "./form_options.js";
import { renderAll } from "./panels_render.js";
import { saveSettings } from "./saved_settings.js";
import { state } from "./state.js";

/** Exécute une action et affiche l'erreur éventuelle dans le panneau RUN. */
async function runAction(action) {
  state.localError = null;
  try { await action(); } catch (error) { state.localError = error.message; }
  renderAll();
}

function pushUdpDestinationToServer() {
  saveSettings();
  clearTimeout(pushUdpDestinationToServer.timer);
  pushUdpDestinationToServer.timer = setTimeout(() => {
    callApi("/api/turret", { host: el.thost.value.trim(), port: Number(el.tport.value) || 5005 })
      .catch((error) => { state.localError = error.message; renderAll(); });
  }, 400); // attend 0,4 s après la dernière frappe
}

export function setupUserActions() {
  el.btnStart.onclick = () => runAction(() => callApi("/api/start", readFormParameters()));
  el.btnStop.onclick = () => runAction(() => callApi("/api/stop", {}));
  el.btnPreview.onclick = () =>
    runAction(() => callApi("/api/preview", { ...readFormParameters(), on: state.run.state !== "preview" }));

  // Changer de caméra recharge ses résolutions
  el.source.onchange = () => { loadCameraModes(); saveSettings(); };
  for (const key of ["model", "mode", "decoder", "track", "conf", "nms", "reticle"]) {
    el[key].addEventListener("change", saveSettings);
  }

  // Destination UDP: appliquée en direct, même pendant que la détection tourne
  el.thost.addEventListener("input", pushUdpDestinationToServer);
  el.tport.addEventListener("input", pushUdpDestinationToServer);

  // Détection des caméras branchées à chaud
  setInterval(refreshCameraList, 3000);
  window.addEventListener("focus", refreshCameraList);
}
