// Références vers les éléments de la page (index.html), trouvés une seule fois ici.
const find = (selector) => document.querySelector(selector);

// Formulaire de gauche, boutons, zone vidéo
export const el = {
  model: find("#model"), source: find("#source"), mode: find("#mode"), decoder: find("#decoder"), track: find("#track"),
  conf: find("#conf"), nms: find("#nms"), thost: find("#thost"), tport: find("#tport"),
  btnStart: find("#btn-start"), btnStop: find("#btn-stop"), btnPreview: find("#btn-preview"),
  feed: find("#feed"), overlay: find("#overlay"), stage: find("#stage"), empty: find("#empty"),
  emptyTitle: find("#empty-title"), emptySub: find("#empty-sub"), emptyUrl: find("#empty-url"),
  hud: find("#hud"), hudCount: find("#hud-n"), reticle: find("#reticle"), footRight: find("#foot-right"),
  connection: find("#conn"), log: find("#log"), fpsChart: find("#fpschart"),
  trackBanner: find("#track-banner"), trackState: find("#track-state"), trackDetail: find("#track-detail"),
};

// Panneau "TOURELLE"
export const turretPanel = {
  link: find("#t-link"), estop: find("#t-estop"), modes: [...document.querySelectorAll("#t-modes [data-mode]")],
  radar: find("#radar"), yaw: find("#t-yaw"), pitch: find("#t-pitch"), target: find("#t-target"), command: find("#t-cmd"),
  manual: find("#t-manual"), padButtons: [...document.querySelectorAll("#t-manual [data-key]")], speed: find("#t-speed"),
  invertH: find("#t-inv-h"), invertV: find("#t-inv-v"), zero: find("#t-zero"), home: find("#t-home"),
  tabs: [...document.querySelectorAll("#t-tabs [data-tab]")], statusPage: find("#t-page-status"),
  manualNote: find("#t-manual-note"), padPosition: find("#t-pad-pos"),
};

// Panneau "RUN" (état de la pipeline)
export const runPanel = {
  state: find("#r-state"), pipeline: find("#r-pipeline"), request: find("#r-request"), worker: find("#r-worker"),
  started: find("#r-started"), updated: find("#r-updated"), output: find("#r-output"), udp: find("#r-turret"), error: find("#r-error"),
};

// Panneau "FLUX" (chiffres de performance)
export const streamPanel = { fps: find("#s-fps"), interval: find("#s-ms"), detections: find("#s-n"), frames: find("#s-frames") };
