"""État du suivi affiché au-dessus de la vidéo : VERROUILLÉ, PERDU ou RECHERCHE.

Logique pure (pas de réseau, pas de matériel), mise à jour à chaque résultat de détection :

  locked     une cible est vue (des trous de moins de LOCK_GAP_S sont tolérés : détections manquées)
  lost       la cible a disparu depuis moins de LOST_FOR_S secondes
  searching  aucune cible depuis plus longtemps (ou jamais)
  inactive   la détection ne tourne pas

Avec le tracker activé, un changement d'identifiant compte comme une nouvelle cible
(la durée de verrouillage repart de zéro).
"""

from typing import Optional

LOCK_GAP_S = 0.3
LOST_FOR_S = 3.0


class TrackingStatus:
    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.locked_since: Optional[float] = None
        self.last_seen: Optional[float] = None
        self.target_id: Optional[int] = None

    def update(self, target: Optional[dict], now: float) -> None:
        if not target:
            return
        new_id = target.get("id")
        id_changed = new_id is not None and self.target_id is not None and new_id != self.target_id
        if self.last_seen is None or now - self.last_seen > LOCK_GAP_S or id_changed:
            self.locked_since = now
        if new_id is not None:
            self.target_id = new_id
        self.last_seen = now

    def snapshot(self, now: float, detection_running: bool) -> dict:
        if not detection_running:
            return {"state": "inactive"}
        if self.last_seen is not None:
            gap = now - self.last_seen
            if gap <= LOCK_GAP_S:
                return {"state": "locked", "id": self.target_id, "for_s": round(now - self.locked_since, 1)}
            if gap <= LOST_FOR_S:
                return {"state": "lost", "id": self.target_id, "since_s": round(gap, 1)}
        return {"state": "searching"}
