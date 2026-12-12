// État partagé de l'application et constantes. Tous les autres fichiers lisent / modifient `state`.

export const STATE_LABELS = {
  idle: "Idle", preview: "Camera preview", starting: "Starting", running: "Running",
  stopping: "Stopping…", error: "Error",
};

export const STREAM_URL = `${location.protocol}//${location.host}/stream.mjpg`;
export const SETTINGS_STORAGE_KEY = "uav-ui-v1";

export const state = {
  run: { state: "idle" }, // état de la pipeline, envoyé par le serveur
  telemetry: null,        // dernières mesures (fps, nombre de détections, cible...)
  tracking: null,         // état du suivi : {state: locked | lost | searching | inactive, id, for_s, since_s}
  turret: null,           // état de la tourelle (web_ui/turret_controller.py) : mode, positions, commande...
  feedActive: false,      // le lecteur vidéo est-il connecté à /stream.mjpg ?
  frameWidth: 0,          // taille de la dernière image affichée
  frameHeight: 0,
  localError: null,       // erreur affichée dans le panneau RUN
  gotFirstSnapshot: false,// la connexion au serveur est-elle établie ?
  fpsHistory: [],         // points de la courbe FPS: {t, v}
  lastFpsSampleAt: 0,
  logLineCount: 0,
};
