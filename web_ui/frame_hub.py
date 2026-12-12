"""Boîte aux lettres qui contient la DERNIÈRE image à afficher.

Plusieurs navigateurs peuvent regarder le flux en même temps : chacun attend ici la prochaine
image. Seule la dernière image est conservée (on ne met jamais d'images en retard en file).
"""

import threading
from typing import Optional


class FrameHub:
    def __init__(self):
        self.condition = threading.Condition()
        self.active_source = "idle"  # "run" (détection), "preview" (caméra brute) ou "idle" (rien)
        self.latest_frame: Optional[bytes] = None
        self.sequence_number = 0

    def set_active_source(self, source: str) -> None:
        """Choisit qui a le droit de publier des images, et efface l'image précédente."""
        with self.condition:
            self.active_source = source
            self.latest_frame = None

    def publish(self, source: str, jpeg_frame: bytes) -> None:
        with self.condition:
            if source != self.active_source:
                return  # image d'une ancienne source: on l'ignore
            self.latest_frame = jpeg_frame
            self.sequence_number += 1
            self.condition.notify_all()

    def wait_for_new_frame(self, last_seen_sequence: int, timeout: float = 2.0):
        """Attend une image plus récente que `last_seen_sequence`. Retourne (image, numéro) ou (None, numéro)."""
        with self.condition:
            if self.sequence_number == last_seen_sequence:
                self.condition.wait(timeout)
            if self.sequence_number == last_seen_sequence or self.latest_frame is None:
                return None, last_seen_sequence
            return self.latest_frame, self.sequence_number
