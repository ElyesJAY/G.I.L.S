"""Mesure et affichage de la performance : images/s, détections par image, temps de traitement Python.

Exemple de ligne affichée :   29.5 fps | 0.20 det/f | probe 0.70 ms
"""

import time


class ThroughputStats:
    def __init__(self, print_every_frames: int):
        self.print_every_frames = print_every_frames  # 0 = ne jamais afficher
        self.frames_total = 0
        self.detections_in_window = 0
        self.processing_ms_in_window = 0.0
        self.window_started_at = time.monotonic()

    def count_frame(self, detection_count: int) -> None:
        self.frames_total += 1
        self.detections_in_window += detection_count

    def add_processing_time(self, milliseconds: float) -> None:
        self.processing_ms_in_window += milliseconds

    def print_if_window_is_complete(self) -> None:
        n = self.print_every_frames
        if not n or self.frames_total % n != 0:
            return
        now = time.monotonic()
        fps = n / (now - self.window_started_at)
        print(
            f"{fps:5.1f} fps | {self.detections_in_window / n:4.2f} det/f | "
            f"probe {self.processing_ms_in_window / n:.2f} ms",
            flush=True,
        )
        self.window_started_at = now
        self.detections_in_window = 0
        self.processing_ms_in_window = 0.0
