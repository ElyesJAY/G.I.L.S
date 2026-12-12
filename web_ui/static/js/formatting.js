// Petites fonctions pour afficher les heures et durées.
const pad2 = (n) => String(n).padStart(2, "0");

/** 1795217894 (secondes Unix) -> "00:38:14" */
export const formatClock = (unixSeconds) => {
  const d = new Date(unixSeconds * 1000);
  return `${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}`;
};

/** 125 (secondes) -> "00:02:05" */
export const formatDuration = (seconds) =>
  `${pad2(Math.floor(seconds / 3600))}:${pad2(Math.floor(seconds / 60) % 60)}:${pad2(Math.floor(seconds) % 60)}`;
