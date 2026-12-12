"""Choix de LA cible à suivre parmi toutes les détections d'une image.

Ce fichier ne dépend ni de DeepStream ni de la caméra : c'est de la logique pure,
facile à lire et à tester sur n'importe quel ordinateur.

Règles :
  1. Sans suivi (tracker) : on garde la détection la plus sûre (confiance maximale).
  2. Avec suivi : on "verrouille" l'identifiant de la cible et on la garde tant qu'elle
     est visible, même si une autre détection devient plus confiante (évite de sauter d'un objet à l'autre).
  3. On calcule aussi la position de la cible par rapport au centre de l'image.
"""

from typing import NamedTuple, Optional

from settings import NO_TRACKER_ID


class Detection(NamedTuple):
    """Une boîte détectée dans l'image, en pixels."""

    confidence: float  # 0..1
    object_id: int  # identifiant de suivi (NO_TRACKER_ID si pas de suivi)
    left: float
    top: float
    width: float
    height: float


def compute_normalized_offset(center: float, image_size: int) -> float:
    """Position par rapport au centre de l'image, entre -1 et +1.

    -1 = bord gauche (ou haut), 0 = exactement au centre, +1 = bord droit (ou bas).
    """
    half = image_size / 2.0
    return (center - half) / half


class TargetSelector:
    def __init__(self, keep_tracked_target: bool):
        self.keep_tracked_target = keep_tracked_target
        self.locked_id: Optional[int] = None  # identifiant de la cible verrouillée

    def pick_best_detection(self, detections: list[Detection]) -> Optional[Detection]:
        best = None
        for detection in detections:
            if self.locked_id is not None and detection.object_id == self.locked_id:
                return detection  # la cible verrouillée est toujours visible: on la garde
            if best is None or detection.confidence > best.confidence:
                best = detection
        return best

    def select(self, detections: list[Detection], image_width: int, image_height: int) -> Optional[dict]:
        """Retourne la cible sous forme de dictionnaire, ou None s'il n'y a rien dans l'image."""
        best = self.pick_best_detection(detections)
        if best is None:
            self.locked_id = None
            return None

        center_x = best.left + best.width / 2.0
        center_y = best.top + best.height / 2.0
        has_tracker_id = best.object_id != NO_TRACKER_ID
        self.locked_id = best.object_id if (self.keep_tracked_target and has_tracker_id) else None

        return {
            "id": int(best.object_id) if has_tracker_id else None,
            "conf": round(float(best.confidence), 3),
            "cx": round(center_x, 1),  # centre de la boîte, en pixels
            "cy": round(center_y, 1),
            "w": round(best.width, 1),
            "h": round(best.height, 1),
            "ex": round(compute_normalized_offset(center_x, image_width), 4),  # +x = droite
            "ey": round(compute_normalized_offset(center_y, image_height), 4),  # +y = bas
        }
