// POINT D'ENTRÉE de la page : assemble les modules et démarre l'application.
//
//   dom_elements.js     éléments de la page            state.js          état partagé
//   api_client.js       appels au serveur              formatting.js     heures / durées
//   saved_settings.js   réglages mémorisés             form_options.js   formulaire (modèles, caméras)
//   user_actions.js     boutons et formulaire          live_events.js    flux d'état en direct
//   panels_render.js    mise à jour de l'affichage     canvas_drawing.js réticule, boussole, courbe FPS
//   turret_panel.js     panneau TOURELLE (modes, arrêt d'urgence, commande manuelle)
import { loadFormOptions } from "./form_options.js";
import { connectToLiveEvents } from "./live_events.js";
import { renderAll } from "./panels_render.js";
import { state } from "./state.js";
import { setupTurretPanel } from "./turret_panel.js";
import { setupUserActions } from "./user_actions.js";

setupUserActions();
setupTurretPanel();

window.addEventListener("resize", renderAll);
setInterval(renderAll, 250); // horloge de durée + détection de l'arrivée de la 1re image

(async () => {
  try { await loadFormOptions(); } catch (error) { state.localError = error.message; }
  connectToLiveEvents();
  renderAll();
})();
